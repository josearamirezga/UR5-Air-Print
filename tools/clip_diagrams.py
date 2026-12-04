"""Reproduce the figures and optional 10 mm-high derivative of the report's rail clip."""
import argparse
import hashlib
import sys
from itertools import groupby
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/airprint"))
from airprint.stl_slice import fit_part, read_stl, write_stl
from airprint.toolpath import slice_job

NATIVE = "4e6ab949805e761b0b4771a7422c5e7485e85644378a279c3a8f3291c9646490"
SCALED = "ef03f71c4f969ed8e44aab305a90b4a715d7d21e5b6fb3807299c497115e4cbc"


def verify_hash(path, expected):
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    if digest != expected:
        raise ValueError(f"{path.name} has SHA-256 {digest}. The report case requires {expected}.")
    print(f"{path.name}: SHA-256 {digest}")


def render(output, mesh, dims, plan):
    import numpy as np
    from PIL import Image
    from reportlab.lib.colors import HexColor
    from reportlab.lib.utils import ImageReader
    from reportlab.pdfgen.canvas import Canvas

    layers = {}
    for _, targets in groupby(plan.targets, lambda t: t.contour):
        path = list(targets)
        points = [(t.xyz[0]*1000, t.xyz[1]*1000) for t in path[1:-1]]
        layers.setdefault(path[0].layer, []).append((path[0].kind, points))

    ink, green, orange, slate = '#183447', '#18785E', '#BA5321', '#627887'


    def label(x, y, text, size=9, color=ink, bold=False, align='left'):
        pdf.setFont('Helvetica-Bold' if bold else 'Helvetica', size)
        pdf.setFillColor(HexColor(color))
        {'left':pdf.drawString, 'right':pdf.drawRightString, 'center':pdf.drawCentredString}[align](x,y,text)


    def line(points, color, width=.7, fill=None, dashed=False):
        path = pdf.beginPath()
        path.moveTo(*points[0])
        for point in points[1:]:
            path.lineTo(*point)
        pdf.setStrokeColor(HexColor(color))
        pdf.setLineWidth(width)
        pdf.setLineJoin(1)
        pdf.setLineCap(1)
        if fill:
            pdf.setFillColor(HexColor(fill))
        pdf.setDash([2,2] if dashed else [])
        pdf.drawPath(path, stroke=1, fill=int(bool(fill)))


    def render_solid():
        # Orthographic, shaded triangle rasterization with per-pixel depth test.
        triangles = np.array(mesh, dtype=float)
        basis_x = np.array([.977, -.213, 0])
        basis_y = np.array([.180, .826, .534])
        basis_z = np.cross(basis_x, basis_y)
        vertices = triangles @ np.array([basis_x, -basis_y, basis_z]).T
        vertices -= vertices.min(axis=(0,1))
        vertices *= 28
        w, h = np.ceil(vertices[:,:,:2].max(axis=(0,1))).astype(int) + 2
        zbuf = np.full((h,w), -np.inf)
        raster = np.full((h,w,3), 255, np.uint8)
        light = np.array([-.30,-.45,.85])
        for tri, abc in zip(triangles, vertices):
            norm = np.cross(tri[1]-tri[0],tri[2]-tri[0])
            norm /= max(1e-15, np.linalg.norm(norm))
            if norm @ basis_z < 0:
                norm = -norm
            f = .1 + .9 * max(0., float(norm @ light))
            tone = np.array([19,62,69]) + f*np.array([45,108,72])
            x0,y0=np.floor(abc[:,:2].min(axis=0)).astype(int)
            x1,y1=np.ceil(abc[:,:2].max(axis=0)).astype(int)+1
            yy,xx=np.ogrid[y0:y1,x0:x1]
            a,b,c=abc
            u,v=b-a,c-a
            den=u[0]*v[1]-u[1]*v[0]
            if abs(den)<1.e-12:
                continue
            k=((xx-a[0])*v[1]-(yy-a[1])*v[0])/den
            m=((yy-a[1])*u[0]-(xx-a[0])*u[1])/den
            z=a[2]+k*u[2]+m*v[2]
            current=zbuf[y0:y1,x0:x1]
            visible=(k>=-1.e-9)&(m>=-1.e-9)&(k+m<=1.+1.e-9)&(z>current)
            current[visible]=z[visible]
            raster[y0:y1,x0:x1][visible]=tone
        return Image.fromarray(raster)


    pdf=Canvas(str(output/'clip_geometry.pdf'),pagesize=(488,205))
    pdf.setAuthor("josearamirezga")
    pdf.setTitle('Native rail clip and exploded XY slices')
    label(10,190,'Rail clip at native scale',11,bold=True)
    img=render_solid()
    scale=min(222/img.width,143/img.height)
    pdf.drawImage(ImageReader(img),120-img.width*scale/2,106-img.height*scale/2,
                  img.width*scale,img.height*scale)
    label(10,19,'Bounding dimensions (mm)',9,bold=True)
    label(10,5,'X   %.3f         Y   %.3f         Z   %.3f' % tuple(dims),9)

    label(253,190,'Horizontal cuts, exploded along Z',11,bold=True)
    for layer in range(1,14):
        base=29+11.95*(layer-1)
        def project(p):
            x,y=p
            return 344+3.55*x+.90*y,base+.16*x+1.23*y
        for kind,xy in layers[layer]:
            if kind=='contour':
                line([project(p) for p in xy],green,.65,'#D5EBE3' if layer<13 else '#8CC6B0')
        if layer in (1,12,13):
            tip=max(map(project,layers[layer][0][1]))
            end_y=base+12 if layer==13 else tip[1]
            line([tip,(tip[0]+6,end_y),(436,end_y)],slate,.5)
            label(440,end_y-3.4,('%.3f' if layer==13 else '%.1f') % plan.heights_mm[layer-1],9)
    label(253,5,'Labels give the actual cut heights in mm.',8.8,slate)
    pdf.save()

    pdf=Canvas(str(output/'clip_sections.pdf'),pagesize=(488,137))
    pdf.setAuthor("josearamirezga")
    pdf.setTitle('Rail-clip slices at matching XY scale')
    for i,layer in enumerate((1,2,13)):
        cx, cy = 84 + 161 * i, 72
        def project(p):
            return cx + p[0]*3.28, cy + p[1]*3.28
        z=plan.heights_mm[layer-1]
        label(cx,121,'Layer %d' % layer,11,bold=True,align='center')
        label(cx,107,'Z = %g mm' % z,9,align='center')
        # Keep transfers in the background and omit motion between different cuts.
        paths = layers[layer]
        for (_,previous),(_,following) in zip(paths, paths[1:]):
            line([project(previous[-1]), project(following[0])],slate,.45,dashed=True)
        for kind,xy in paths:
            line([project(p) for p in xy], green if kind=='contour' else orange,
                 .82 if kind=='contour' else .46)
        for x in (-20,0,20):
            tx=cx+x*3.28
            line([(tx,35),(tx,38)],slate,.5)
            label(tx,25,str(x),8.8,slate,align='center')
        line([(cx-20*3.28,35),(cx+20*3.28,35)],slate,.4)
    label(10,5,'X (mm)   ·   Y points up',9)
    for x,color,txt,dashed in [(116,green,'Contour',False),(203,orange,'Infill',False),
                               (277,slate,'Raised travel within layer (+35 mm)',True)]:
        line([(x,8),(x+18,8)],color,1.1,dashed=dashed)
        label(x+23,5,txt,9)
    pdf.save()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stl', type=Path, help='original binary rail-clip STL, in mm')
    parser.add_argument('--output', type=Path, required=True, help='local output directory')
    parser.add_argument('--scaled', action='store_true', help='also write the local 10 mm case')
    parser.add_argument('--no-plots', action='store_true', help='skip PDF rendering and optional dependencies')
    args = parser.parse_args()
    verify_hash(args.stl, NATIVE)
    mesh, dims, _ = fit_part(read_stl(args.stl), 1., (140,140,80))
    native = slice_job(args.stl, mode='infill')
    args.output.mkdir(parents=True, exist_ok=True)
    if args.scaled:
        target = args.output / 'clip10.stl'
        if not target.exists():
            factor = 10. / dims[2]
            resized = [[tuple(c * factor for c in vertex) for vertex in tri] for tri in mesh]
            write_stl(target, resized)
        verify_hash(target, SCALED)
    if not args.no_plots:
        render(args.output, mesh, dims, native)
    print(f"Native clip: {native.contours} contours, {native.infill_strokes} hatch strokes, "
          f"{native.length_m:.5f} m of process motion")


if __name__ == '__main__':
    main()
