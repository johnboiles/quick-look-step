#!/usr/bin/env python3
"""Check one fixed sphere fixture against an explicitly supplied STEPMSH1 mesh.

Python standard library only. No CAD/runtime invocation, golden mesh, build record,
or provider is required. All geometric gates use exact Fraction arithmetic;
decimal summaries are descriptive only. See docs/sphere-quality-regression.md.
"""
from collections import Counter, defaultdict
from fractions import Fraction as F
from pathlib import Path
import argparse, hashlib, json, math, os, struct, sys

SOURCE_SHA='b942c37d04822cabfab65c7fafb7b1187698e9a57ad1f8c8076e8855d4191391'
R=F(7)

def pin(path):
    path=Path(path).resolve(strict=True); raw=path.read_bytes()
    return {'path':str(path),'bytes':len(raw),'sha256':hashlib.sha256(raw).hexdigest()}

def save(path,value):Path(path).write_text(json.dumps(value,indent=2,allow_nan=False)+'\n')
def dot(a,b):return sum(x*y for x,y in zip(a,b))
def sub(a,b):return tuple(x-y for x,y in zip(a,b))
def cross(a,b):return (a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0])
def rat(value):return str(value.numerator)+'/'+str(value.denominator)
def vector(value):return [rat(x) for x in value]

def decode(data):
    assert data[:8]==b'STEPMSH1'
    nv,nt=struct.unpack_from('<II',data,8)
    assert 0<nv<=4096 and 0<nt<=4096
    assert len(data)==88+40*nv+12*nt
    header=struct.unpack_from('<9d',data,16)
    assert all(math.isfinite(x) for x in header)
    assert tuple(header[3:])==(-7.,-7.,-7.,7.,7.,7.)
    origin=tuple(F.from_float(x) for x in header[:3])
    records=[struct.unpack_from('<10f',data,88+40*i) for i in range(nv)]
    assert all(math.isfinite(x) for row in records for x in row)
    points=[tuple(origin[k]+F.from_float(row[k]) for k in range(3)) for row in records]
    normals=[tuple(F.from_float(x) for x in row[3:6]) for row in records]
    indices=struct.unpack_from('<'+str(3*nt)+'I',data,88+40*nv)
    assert all(i<nv for i in indices) and set(indices)==set(range(nv))
    triangles=[tuple(indices[i:i+3]) for i in range(0,len(indices),3)]
    return points,normals,triangles

def triangle_data(a,b,c):
    u=sub(b,a);v=sub(c,a);n=cross(u,v)
    g11=dot(u,u);g12=dot(u,v);g22=dot(v,v);det=g11*g22-g12*g12
    nn=dot(n,n);h=dot(n,a)
    assert det==nn and det>0, 'Packed triangle is degenerate'
    assert h>0, 'Facet faces toward the sphere center'
    return {'a':a,'b':b,'c':c,'u':u,'v':v,'n':n,'nn':nn,'h':h,
            'g11':g11,'g12':g12,'g22':g22,'det':det,'au':dot(a,u),'av':dot(a,v)}

def radial_extrema(t):
    vertices=(t['a'],t['b'],t['c'])
    candidates=[(dot(p,p),'vertex'+str(i),None) for i,p in enumerate(vertices)]
    for i in range(3):
        p=vertices[i];e=sub(vertices[(i+1)%3],p);ee=dot(e,e)
        assert ee>0
        lam=max(F(0),min(F(1),-dot(p,e)/ee))
        q=tuple(p[k]+lam*e[k] for k in range(3))
        candidates.append((dot(q,q),'edge'+str(i),lam))
    # Orthogonal origin projection: solve the two-dimensional Gram system.
    su=-t['au'];sv=-t['av']
    s=(su*t['g22']-sv*t['g12'])/t['det']
    v=(sv*t['g11']-su*t['g12'])/t['det']
    if s>=0 and v>=0 and s+v<=1:
        q=tuple(t['a'][k]+s*t['u'][k]+v*t['v'][k] for k in range(3))
        squared=dot(q,q)
        assert squared==t['h']*t['h']/t['nn']
        candidates.append((squared,'interior',(s,v)))
    minimum=min(candidates,key=lambda row:row[0]);maximum=max(dot(p,p) for p in vertices)
    return minimum,maximum

def connected(adjacency,start):
    seen=set();pending=[start]
    while pending:
        node=pending.pop()
        if node in seen:continue
        seen.add(node);pending.extend(adjacency[node]-seen)
    return seen

def topology(points,normals,triangles):
    unique={};weld=[]
    for p in points:
        if p not in unique:unique[p]=len(unique)
        weld.append(unique[p])
    incidence=Counter();directions=Counter();adjacency=defaultdict(set)
    pole_points=[(F(0),F(0),R),(F(0),F(0),-R)]
    assert all(p in unique for p in pole_points)
    poles={unique[p]:p for p in pole_points};links={p:Counter() for p in poles}
    for ids in triangles:
        w=tuple(weld[i] for i in ids);assert len(set(w))==3
        for i in range(3):
            a,b=w[i],w[(i+1)%3];edge=min(a,b),max(a,b)
            incidence[edge]+=1;directions[edge]+=1 if a<b else -1
            adjacency[a].add(b);adjacency[b].add(a)
        for pole in poles:
            if pole in w:
                others=[x for x in w if x!=pole];links[pole][tuple(sorted(others))]+=1
    assert all(count==2 and directions[edge]==0 for edge,count in incidence.items())
    assert len(connected(adjacency,0))==len(unique)
    assert len(unique)-len(incidence)+len(triangles)==2
    pole_rows=[]
    for pole,p in poles.items():
        link=links[pole];assert link and all(v==1 for v in link.values())
        neighbors=defaultdict(set)
        for a,b in link:neighbors[a].add(b);neighbors[b].add(a)
        assert all(len(v)==2 for v in neighbors.values())
        assert len(connected(neighbors,next(iter(neighbors))))==len(neighbors)
        packed_ids=[i for i,g in enumerate(weld) if g==pole]
        wanted=(F(0),F(0),F(1) if p[2]>0 else F(-1))
        assert all(normals[i]==wanted for i in packed_ids)
        pole_rows.append({'point':vector(p),'packed_vertex_ids':packed_ids,'incident_triangles':sum(link.values()),
                          'link_vertices':len(neighbors),'link_edges':len(link),'one_simple_cycle':True,'exact_pole_normals':True})
    return {'welded_vertices':len(unique),'edges':len(incidence),'faces':len(triangles),'components':1,
            'euler':2,'closed_opposite_directed_edge_pairs':True,'poles':pole_rows}

def ray_points():
    result=[('north',(F(0),F(0),R)),('south',(F(0),F(0),-R))]
    for s in (F(1,32),F(1,8),F(1,2),F(1),F(2),F(8),F(32)):
        for sign in (-1,0,1):
            t=sign*s/F(64);den=1+s*s+t*t
            q=(R*2*s/den,R*2*t/den,R*(1-s*s-t*t)/den)
            assert dot(q,q)==R*R
            result.append(('s='+rat(s)+',side='+str(sign),q))
    assert len(result)==23 and len({q for _,q in result})==23
    return result

def ray_check(name,q,triangles,delta):
    hits=defaultdict(list)
    for i,t in enumerate(triangles):
        den=dot(t['n'],q)
        if den<=0:continue  # h>0 was proved; no positive ray-plane hit here.
        lam=t['h']/den
        wu=lam*dot(q,t['u'])-t['au'];wv=lam*dot(q,t['v'])-t['av']
        su=wu*t['g22']-wv*t['g12'];sv=wv*t['g11']-wu*t['g12']
        if su>=0 and sv>=0 and su+sv<=t['det']:
            assert lam>0 and den>0
            hits[lam].append(i)
    assert len(hits)==1, name+': expected one distinct positive intersection parameter (incident triangles deduplicated)'
    lam,incident=next(iter(hits.items()));gap=R*abs(1-lam)
    assert gap<=delta, name+': reverse ray distance exceeds fixed linear request'
    return {'name':name,'analytic_point':vector(q),'lambda':rat(lam),'radial_gap_mm':rat(gap),
            'incident_triangles':incident,'distinct_positive_hits':1,'all_incident_hits_outward':True,
            'within_requested_linear':True}

def vertex_normal_certificates(points,normals,angle_squared,certificates):
    assert len(points)==len(normals) and points
    maximum=F(0)
    for i,(p,n) in enumerate(zip(points,normals)):
        pp=dot(p,p);nn=dot(n,n);pn=dot(p,n)
        assert pp>0 and nn>0 and pn>0, 'Stored normal does not point into the analytic radial hemisphere'
        c=cross(p,n);cc=dot(c,c);denominator=pp*nn
        assert cc+pn*pn==denominator  # Exact Lagrange identity; no normalized floats.
        sine_squared=cc/denominator
        assert 0<=sine_squared<=angle_squared, 'Stored vertex-normal/radial angle exceeds fixed angular request'
        certificates.append({'vertex':i,'point_radius_squared':rat(pp),'normal_length_squared':rat(nn),
            'positive_radial_dot':rat(pn),'radial_cross_squared':rat(cc),
            'stored_normal_radial_sine_squared':rat(sine_squared),'within_fixed_vertex_angular':True})
        maximum=max(maximum,sine_squared)
    return maximum

def all_vertex_links(points,triangles):
    """Additional abstract-manifold gates; existing topology() stays unchanged."""
    unique={};weld=[]
    for p in points:
        if p not in unique:unique[p]=len(unique)
        weld.append(unique[p])
    coordinates=list(unique);links=[Counter() for _ in coordinates];faces=set();edges=set()
    for ids in triangles:
        w=tuple(weld[i] for i in ids)
        assert len(set(w))==3, 'Repeated welded vertex in a face'
        face=tuple(sorted(w))
        assert face not in faces, 'Duplicate unordered welded face'
        faces.add(face)
        for i,v in enumerate(w):
            edge=tuple(sorted((v,w[(i+1)%3])));edges.add(edge)
            other=tuple(sorted(x for x in w if x!=v));links[v][other]+=1
    rows=[]
    for vertex,link in enumerate(links):
        assert link and all(count==1 for count in link.values()), 'Repeated or absent vertex-link edge'
        neighbors=defaultdict(set)
        for a,b in link:
            assert a!=b
            neighbors[a].add(b);neighbors[b].add(a)
        assert len(neighbors)>=3 and all(len(v)==2 for v in neighbors.values()), 'Vertex link is not a simple cycle'
        assert len(connected(neighbors,next(iter(neighbors))))==len(neighbors), 'Disconnected vertex link'
        rows.append({'welded_vertex':vertex,'link_vertices':len(neighbors),
                     'link_edges':[list(edge) for edge in sorted(link)],'one_simple_cycle':True})
    edge_planes=[]
    for a,b in sorted(edges):
        n=cross(coordinates[a],coordinates[b])
        assert dot(n,n)>0, 'Edge and sphere center are collinear'
        edge_planes.append(((a,b),n))
    return {'welded_vertices':len(coordinates),'unique_welded_faces':len(faces),
            'edges':len(edges),'all_vertex_links_one_simple_cycle':True,
            'duplicate_welded_faces':0,'vertex_links':rows},edge_planes


def global_reverse_degree(points,ids,data,delta,old_topology,certificate):
    """Exact degree witness separate from ray_check() and its lambda dedupe.

    The old whole-triangle radial/facet gates, topology and 23 rays must already
    have passed. No candidate beyond the fixed ray_points() list is considered.
    """
    certificate.update(status='checking',candidate_policy='first globally edge-plane-avoiding member of the fixed 23 rays',
                       rejected_candidates=[],global_radial_surjectivity=False)
    manifold,edge_planes=all_vertex_links(points,ids)
    assert manifold['welded_vertices']==old_topology['welded_vertices']
    assert manifold['edges']==old_topology['edges']
    assert manifold['unique_welded_faces']==old_topology['faces']==len(data)
    assert old_topology['closed_opposite_directed_edge_pairs'] and old_topology['components']==1
    certificate['additional_manifold_topology']=manifold
    for name,q in ray_points():
        zeros=next((edge for edge,n in edge_planes if dot(q,n)==0),None)
        if zeros is not None:
            certificate['rejected_candidates'].append({'name':name,'first_coplanar_edge':list(zeros)})
            continue
        certificate['witness']={'name':name,'analytic_point':vector(q),
            'edge_plane_dots':[{'edge':list(edge),'dot':rat(dot(q,n))} for edge,n in edge_planes]}
        break
    else:
        raise AssertionError('No globally edge-plane-avoiding witness among the fixed 23 rays')
    assert dot(q,q)==R*R
    hits=[]
    certificate['strict_triangle_hits']=hits
    for i,t in enumerate(data):
        assert t['h']>0 and t['det']>0
        den=dot(t['n'],q)
        if den<=0:continue
        lam=t['h']/den
        wu=lam*dot(q,t['u'])-t['au'];wv=lam*dot(q,t['v'])-t['av']
        su=wu*t['g22']-wv*t['g12'];sv=wv*t['g11']-wu*t['g12']
        if su>=0 and sv>=0 and su+sv<=t['det']:
            assert su>0 and sv>0 and su+sv<t['det'], 'Generic witness unexpectedly meets a face boundary'
            assert lam>0
            hits.append({'triangle':i,'lambda':rat(lam),'ray_plane_denominator':rat(den),
                'barycentric_numerators':vector((t['det']-su-sv,su,sv)),
                'barycentric_denominator':rat(t['det']),'local_degree':1})
    certificate['triangles_checked']=len(data)
    certificate['strict_hit_count']=len(hits)
    assert len(hits)==1, 'First generic fixed ray must have exactly one abstract triangle preimage'
    # All local degrees are +1 because h/|x|^3 > 0. The unique regular preimage
    # proves degree +1, hence surjectivity; the already proved radial band then
    # bounds the reverse distance for every sphere direction, including edges.
    certificate.update(status='passed',degree=1,hit_multiplicity='per abstract triangle; no lambda deduplication',
        global_radial_surjectivity=True,global_reverse_radial_bound_mm=rat(delta),
        global_Hausdorff_bound_mm=rat(delta),
        distance_derivation='Surjectivity plus the existing whole-triangle [R-delta,R+delta] radial band.',
        self_intersection_or_embedding_claim=False,interpolated_normal_claim=False)


def main():
    if not __debug__:
        raise SystemExit('Run without Python -O: this regression uses assertions as gates.')
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--source',type=Path,required=True,help='Unchanged fixtures/generated/sphere.step')
    ap.add_argument('--mesh',type=Path,required=True,help='STEPMSH1 output to check; no fixed mesh hash')
    ap.add_argument('--output',type=Path,required=True,help='Fresh JSON certificate path; parent must exist')
    a=ap.parse_args()
    assert not a.output.exists(),'A fresh result is required; no overwrite or retry mode'
    source=pin(a.source);mesh=pin(a.mesh)
    assert source['sha256']==SOURCE_SHA,'This regression accepts only the fixed radius-7 sphere source'
    result={'format_version':1,'status':'running','checker':pin(__file__),
            'pid':os.getpid(),'argv':sys.argv,'python':sys.version,'source':source,'mesh':mesh,
            'geometry':{'center_mm':[0,0,0],'radius_mm':7},
            'fixed_requests':{'linear_mm':0.1,'angular_radians':0.3},
            'limits':{'vertices':4096,'triangles':4096,'reverse_rays':23},
            'model_imports':0,'runtime_invocations':0,'compilers':0,
            'arithmetic':'exact fractions of decoded IEEE values',
            'global_reverse_Hausdorff_claim':False,'timing_claim':False,
            'global_reverse_certificate':{'status':'not_checked'},
            'limitations':[
                'Caller supplies mesh/source association; this tool does not prove conversion provenance.',
                'Fixed fixture regression, requiring source bounds and exact north/south pole vertices/normals.',
                'Whole-triangle radial and facet/radial cone checks cover every triangle point.',
                'Stored normals retain incident-facet hemisphere and exact pole checks; each packed vertex also has a radial-direction angular certificate. No interpolated interior-normal or unit-length guarantee.',
                'Existing topology and pole regressions remain; the additional global certificate requires every welded vertex link to be a simple cycle and unique welded faces. No embedding or general self-intersection claim.',
                'All 23 old reverse-ray probes remain. Global reverse Hausdorff is claimed only after the separate exact degree-one witness and whole-triangle radial-band proof pass.',
                'RGBA is finite but not compared with source appearance; other models and settings are outside scope.'
            ],'triangle_certificates':[],'rays':[]}
    with a.output.open('x') as handle:
        handle.write(json.dumps(result,indent=2,allow_nan=False)+'\n')
    try:
        points,normals,ids=decode(Path(mesh['path']).read_bytes())
        delta=F.from_float(0.1);alpha=F.from_float(0.3)
        assert 0<delta<R and 0<alpha<1
        lo=(R-delta)**2;hi=(R+delta)**2;sine_lower=alpha-alpha**3/6;angle_squared=sine_lower**2
        assert 0<sine_lower<1
        result['thresholds']={'radius_mm':rat(R),'linear_mm':rat(delta),'angular_radians':rat(alpha),
                              'lower_radius_squared':rat(lo),'upper_radius_squared':rat(hi),
                              'sufficient_sine_squared':rat(angle_squared),'threshold_changes':False}
        data=[];minima=[];maxima=[];angles=[]
        for i,tri in enumerate(ids):
            t=triangle_data(*(points[j] for j in tri));data.append(t)
            assert all(dot(t['n'],normals[j])>0 for j in tri),'Stored normal disagrees with facet orientation'
            minimum,maximum=radial_extrema(t);value,kind,where=minimum
            assert lo<=value<=maximum<=hi,'Whole packed triangle leaves the fixed sphere radial band'
            sin_squared=(t['nn']*maximum-t['h']**2)/(t['nn']*maximum)
            assert 0<=sin_squared<=angle_squared,'Facet/analytic normal cone exceeds fixed angular request'
            location=[rat(x) for x in where] if isinstance(where,tuple) else (rat(where) if where is not None else None)
            result['triangle_certificates'].append({'triangle':i,'minimum_radius_squared':rat(value),
                'minimum_location_kind':kind,'minimum_location_parameter':location,'maximum_radius_squared':rat(maximum),
                'outward_plane_numerator':rat(t['h']),'maximum_facet_radial_sine_squared':rat(sin_squared),
                'all_points_within_linear':True,'all_points_within_facet_angular':True,'stored_normals_in_incident_facet_hemisphere':True})
            minima.append(value);maxima.append(maximum);angles.append(sin_squared)
        result['topology']=topology(points,normals,ids)
        result['counts']={'vertices':len(points),'triangles':len(ids),'triangle_certificates':len(data),'ray_probes':23}
        result['stage']='triangles_and_topology_passed';save(a.output,result)
        for name,q in ray_points():
            result['rays'].append(ray_check(name,q,data,delta))
        assert len(result['rays'])==23
        min_sq=min(minima);max_sq=max(maxima);max_angle=max(angles)
        result['exact_extrema']={'minimum_radius_squared':rat(min_sq),'maximum_radius_squared':rat(max_sq),
                                 'maximum_facet_radial_sine_squared':rat(max_angle)}
        result['descriptive_decimal_only']={'maximum_inward_radial_gap_mm':max(0.,7.-math.sqrt(float(min_sq))),
            'maximum_outward_radial_gap_mm':max(0.,math.sqrt(float(max_sq))-7.),
            'maximum_facet_radial_angle_radians':math.asin(math.sqrt(float(max_angle))),
            'maximum_probed_reverse_radial_gap_mm':max(float(F(row['radial_gap_mm'])) for row in result['rays'])}
        result['vertex_normal_certificates']=[]
        vertex_angle=vertex_normal_certificates(points,normals,angle_squared,result['vertex_normal_certificates'])
        result['vertex_normal_summary']={'vertices_checked':len(points),
            'maximum_stored_normal_radial_sine_squared':rat(vertex_angle),
            'reference':'outward radial direction at each exact packed point, center zero',
            'independent_fixed_angular_bound':True,'interpolated_interior_normal_claim':False,
            'normal_unit_length_claim':False,
            'descriptive_maximum_angle_radians':math.asin(math.sqrt(float(vertex_angle)))}
        result['stage']='global_reverse_degree_check'
        global_reverse_degree(points,ids,data,delta,result['topology'],result['global_reverse_certificate'])
        assert pin(a.source)==source and pin(a.mesh)==mesh, 'Input changed during checking'
        result['global_reverse_Hausdorff_claim']=True
        result['status']='passed';result['stage']='complete';save(a.output,result)
        print(json.dumps({'status':'passed','triangles':len(data),'rays':23,'result':pin(a.output),
                          'descriptive_decimal_only':result['descriptive_decimal_only']}))
    except BaseException as error:
        result['status']='stopped';result['error']=str(error) or type(error).__name__;save(a.output,result);raise

if __name__=='__main__':main()
