"""Conservative geodesic headland coverage for simple convex fields.

Coordinates stay [latitude, longitude]. Fails closed on unsupported geometry.
The returned segments are tagged with implement state.
"""
from math import acos, atan2, ceil, cos, degrees, hypot, pi, radians, sin, sqrt, tan
from .geodesy import Geodesy as G


def mod(a):
    return a % (2*pi)


def difference(a, b):
    return (a-b+180) % 360 - 180


def area_sign(poly):
    return sum(poly[i][1]*poly[(i+1)%len(poly)][0] -
               poly[(i+1)%len(poly)][1]*poly[i][0] for i in range(len(poly)))


def inside(p, poly):
    lat, lon = p
    flag = False
    for a, b in zip(poly, poly[1:] + poly[:1]):
        if (a[0] > lat) != (b[0] > lat):
            if lon < a[1] + (lat-a[0])*(b[1]-a[1])/(b[0]-a[0]):
                flag = not flag
    return flag


def vec(p):
    a,b=map(radians,p)
    return (cos(a)*cos(b), cos(a)*sin(b), sin(a))


def cross(a,b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def norm(a):
    n=sqrt(sum(v*v for v in a))
    if n < 1e-14:
        raise ValueError('Parallel or degenerate offset edges')
    return tuple(v/n for v in a)


def intersection(a,b,c,d,near):
    n=norm(cross(norm(cross(vec(a),vec(b))), norm(cross(vec(c),vec(d)))))
    pts=[]
    for s in (1,-1):
        x,y,z=(s*v for v in n)
        pts.append([degrees(atan2(z,hypot(x,y))),degrees(atan2(y,x))])
    return min(pts,key=lambda p:G.distancebet(p,near))


def offset_ring(poly, distance):
    n=len(poly)
    inward=-90 if area_sign(poly)>0 else 90
    edges=[]
    for i in range(n):
        a,b=poly[i],poly[(i+1)%n]
        bearing=G.angle(a,b)[0]+inward
        edges.append((G.points(a,distance,bearing),G.points(b,distance,bearing)))
    out=[intersection(*edges[i-1],*edges[i],poly[i]) for i in range(n)]
    if any(not inside(p,poly) for p in out):
        raise ValueError('Offset leaves the field; concave or narrow field needs a polygon-offset planner')
    if area_sign(out)*area_sign(poly)<=0:
        raise ValueError('Offset polygon collapsed')
    return out


def rounded_ring(poly, radius, step=0.35, with_edges=False):
    n=len(poly); tang=[]
    for i in range(n):
        prev,v,nxt=poly[i-1],poly[i],poly[(i+1)%n]
        incoming=G.angle(prev,v)[0]; outgoing=G.angle(v,nxt)[0]
        turn=difference(outgoing,incoming)
        if abs(turn)<0.01:
            tang.append((v,v,[],incoming,outgoing)); continue
        if abs(turn)>=175:
            raise ValueError('Headland corner too sharp for this fillet')
        trim=radius*tan(radians(abs(turn))/2)
        if trim >= min(G.distancebet(prev,v),G.distancebet(v,nxt))/2 - 0.02:
            raise ValueError('Insufficient edge length for minimum-radius corner')
        entry=G.points(v,trim,incoming+180)
        exit=G.points(v,trim,outgoing)
        side=1 if turn>0 else -1
        center=G.points(entry,radius,incoming+side*90)
        radial=G.angle(center,entry)[0]
        count=max(2,ceil(radius*radians(abs(turn))/step))
        arc=[G.points(center,radius,radial+side*abs(turn)*j/count)
             for j in range(1,count)]
        tang.append((entry,exit,arc,incoming,outgoing))
    for i in range(n):
        if G.distancebet(tang[i][1],tang[(i+1)%n][0])<0.05:
            raise ValueError('Adjacent corner fillets overlap')
    # Entry at each vertex, arc, exit, then straight to next entry.
    out=[]; exits=[]; entries=[]
    for entry,exit,arc,_,_ in tang:
        entries.append(len(out))
        out.extend([entry]+arc+[exit])
        exits.append(len(out)-1)
    edges=[(exits[i],entries[(i+1)%n]) for i in range(n)]
    return (out,edges) if with_edges else out


def dubins_options(start,heading,goal,goal_heading,radius):
    """Six analytic Dubins families; sample geodesically, not in projected XY."""
    d=G.distancebet(start,goal)/radius
    theta=radians(heading-G.angle(start,goal)[0])
    alpha=mod(-theta); beta=mod(radians(heading-goal_heading)-theta)
    sa,sb,ca,cb=sin(alpha),sin(beta),cos(alpha),cos(beta)
    cab=cos(alpha-beta)
    solutions=[]
    def add(mode,p2,t,p,q):
        if p2>=-1e-10:
            solutions.append((mode,(mod(t),sqrt(max(0,p2)) if p is None else p,mod(q))))
    x=2+d*d-2*cab+2*d*(sa-sb)
    if x>=0:
        tmp=atan2(cb-ca,d+sa-sb); add('LSL',x,-alpha+tmp,None,beta-tmp)
    x=2+d*d-2*cab+2*d*(sb-sa)
    if x>=0:
        tmp=atan2(ca-cb,d-sa+sb); add('RSR',x,alpha-tmp,None,-beta+tmp)
    x=-2+d*d+2*cab+2*d*(sa+sb)
    if x>=0:
        p=sqrt(x); tmp=atan2(-ca-cb,d+sa+sb)-atan2(-2,p)
        add('LSR',x,-alpha+tmp,p,-beta+tmp)
    x=-2+d*d+2*cab-2*d*(sa+sb)
    if x>=0:
        p=sqrt(x); tmp=atan2(ca+cb,d-sa-sb)-atan2(2,p)
        add('RSL',x,alpha-tmp,p,beta-tmp)
    x=(6-d*d+2*cab+2*d*(sa-sb))/8
    if abs(x)<=1:
        p=mod(2*pi-acos(x)); t=mod(alpha-atan2(ca-cb,d-sa+sb)+p/2)
        add('RLR',0,t,p,alpha-beta-t+p)
    x=(6-d*d+2*cab+2*d*(-sa+sb))/8
    if abs(x)<=1:
        p=mod(2*pi-acos(x)); t=mod(-alpha-atan2(ca-cb,d+sa-sb)+p/2)
        add('LRL',0,t,p,beta-alpha-t+p)
    return sorted(solutions,key=lambda x:sum(x[1]))


def sample_dubins(start,heading,goal,goal_heading,radius,mode,lengths,step):
    path=[start]; p=start; h=heading
    for action,amount in zip(mode,lengths):
        if amount<1e-10: continue
        length=amount*radius
        count=max(1,ceil(length/step))
        origin=p; initial=h
        for j in range(1,count+1):
            q=amount*j/count
            if action=='S':
                p=G.points(origin,q*radius,initial); h=initial
            else:
                side=-1 if action=='L' else 1
                center=G.points(origin,radius,initial+side*90)
                p=G.points(center,radius,G.angle(center,origin)[0]+side*degrees(q))
                h=(initial+side*degrees(q))%360
            path.append(p)
    if G.distancebet(p,goal)>0.15 or abs(difference(h,goal_heading))>1:
        return None
    path[-1]=goal
    return path


def footprint_valid(path,boundary,width,vehicle_half_width,front=0,rear=0,step=0.35):
    """Check swept tractor/implement cross-sections, including front/rear overhang."""
    half=max(width/2,vehicle_half_width)
    for i,p in enumerate(path):
        a=path[max(0,i-1)]; b=path[min(len(path)-1,i+1)]
        if G.distancebet(a,b)<0.01: continue
        h=G.angle(a,b)[0]
        for longitudinal in (-rear,0,front):
            q=G.points(p,longitudinal,h)
            for lateral in (-half,0,half):
                pt=G.points(q,lateral,h+90)
                if not inside(pt,boundary): return False
    return True


def distance_along(start, bearing, point):
    d=G.distancebet(start,point)
    return d*cos(radians(difference(G.angle(start,point)[0],bearing)))


def point_on_edge(ring, edge, along):
    a,b=ring[edge[0]],ring[edge[1]]
    h=G.angle(a,b)[0]
    return G.points(a,along,h)


def smooth_shift_length(lateral,radius):
    """Solve the forward run for a sinusoidal-curvature S at k_max=1/radius."""
    if lateral<=0:
        raise ValueError('Adjacent pass spacing must be positive')
    def displacement(length):
        n=max(48,ceil(length/.15)); ds=length/n
        heading=0.; sideways=0.
        for i in range(n):
            mid=(i+.5)*ds
            angle=length/(2*pi*radius)*(1-cos(2*pi*mid/length))
            heading+=ds*cos(angle)
            sideways+=ds*sin(angle)
        return sideways
    # Keep heading within 90 degrees of the side's forward direction.
    high=(pi*pi/2-.02)*radius
    if displacement(high)<lateral:
        raise ValueError('Headland pass spacing too large for monotone smooth S-shift')
    low=0.
    for _ in range(40):
        mid=(low+high)/2
        if displacement(mid)<lateral: low=mid
        else: high=mid
    return (low+high)/2


def s_lane_change(start,heading,lateral,radius,side,step=0.20,length=None):
    """Continuous-curvature geodesic S: k(s)=side*sin(2*pi*s/L)/R.

    Heading and curvature are zero relative to the straight at both ends.
    """
    length=length or smooth_shift_length(lateral,radius)
    count=max(48,ceil(length/step)); ds=length/count
    points=[start]; pose=start
    for j in range(count):
        mid=(j+.5)*ds
        angle=length/(2*pi*radius)*(1-cos(2*pi*mid/length))
        pose=G.points(pose,ds,heading+side*degrees(angle))
        points.append(pose)
    return points


def segment_of_ring(ring,edge,start,end,full=False):
    """Travel forward from start to end on the selected straight edge."""
    i,j=edge; n=len(ring)
    h=G.angle(ring[i],ring[j])[0]
    start_along=distance_along(ring[i],h,start)
    end_along=distance_along(ring[i],h,end)
    if start_along< -0.05 or end_along< -0.05:
        raise ValueError('Spiral seam falls outside straight side')
    if not full and start_along <= end_along + 0.05:
        raise ValueError('Spiral seam has insufficient working run')
    if full and G.distancebet(start,end)>0.03:
        raise ValueError('Outer-loop closure point mismatch')
    out=[start]
    k=j
    while True:
        out.append(ring[k]); k=(k+1)%n
        if k==i: break
    out.append(ring[i]); out.append(end)
    return out


def densify(path,step=0.35):
    out=[path[0]]
    for a,b in zip(path,path[1:]):
        d=G.distancebet(a,b)
        if d<1e-5: continue
        h=G.angle(a,b)[0]; n=max(1,ceil(d/step))
        out.extend(G.points(a,d*j/n,h) for j in range(1,n))
        out.append(b)
    return out


def start_connector(start,heading,goal,goal_heading,boundary,radius,width,
                    vehicle_half_width,front,rear):
    options=[]
    for mode,lengths in dubins_options(start,heading,goal,goal_heading,radius):
        # A full-circle-style CCC connector is never an acceptable entry to the spiral.
        if mode not in ('LSL','RSR','RSL','LSR'): continue
        if lengths[0]+lengths[2]>1.5*pi: continue
        pts=sample_dubins(start,heading,goal,goal_heading,radius,mode,lengths,.25)
        if pts and footprint_valid(pts,boundary,width,vehicle_half_width,front,rear):
            options.append((sum(lengths)*radius,pts))
    return min(options,key=lambda item:item[0]) if options else None


def generate_headland_coverage(interior,boundary,width,radius,wheelbase,
                               vehicle_width=None,front_overhang=0,rear_overhang=0,
                               margin=0.05):
    """Continuous inward-to-outward headland spiral; implement always down.

    Supports simple convex fields only. All route points are [lat, lon].
    Returns [initial_connector, ring_0, S_0, ring_1, ..., outer_ring].
    """
    if len(interior)<2 or width<=0 or radius<=0 or wheelbase<=0:
        raise ValueError('Invalid path or vehicle dimensions')
    if vehicle_width is not None and vehicle_width<=0:
        raise ValueError('vehicle_width must be positive')
    if front_overhang<0 or rear_overhang<0:
        raise ValueError('Overhang dimensions must be nonnegative')
    poly=[list(e[0]) for e in boundary]
    if len(poly)>1 and G.distancebet(poly[0],poly[-1])<0.01: poly.pop()
    if len(poly)<3: raise ValueError('Invalid field boundary')
    sign=1 if area_sign(poly)>0 else -1
    for i in range(len(poly)):
        a,b,c=poly[i-1],poly[i],poly[(i+1)%len(poly)]
        if sign*difference(G.angle(b,c)[0],G.angle(a,b)[0])>0.5:
            raise ValueError('Concave field requires topology-aware offset and corner planner')
    vehicle_half_width=(vehicle_width or width)/2
    depth=width+radius
    offsets=[]; off=max(width/2,vehicle_half_width)+margin
    while off<=depth+width/2+1e-9:
        offsets.append(off); off+=width
    if not offsets: raise ValueError('Headland too narrow for vehicle and implement')
    # Inner pass first: the final interior track meets this pass without crossing outer passes.
    rings=[]
    for off in reversed(offsets):
        raw=offset_ring(poly,off)
        ring,edges=rounded_ring(raw,radius,with_edges=True)
        if not footprint_valid(densify(ring+[ring[0]]),poly,width,vehicle_half_width,
                               front_overhang,rear_overhang):
            raise ValueError('Headland loop exceeds field boundary')
        rings.append((ring,edges))
    pose=list(interior[-1])
    last=next((p for p in reversed(interior[:-1]) if G.distancebet(p,pose)>0.01),None)
    if last is None: raise ValueError('Cannot determine final interior heading')
    heading=G.angle(last,pose)[0]
    if len(rings)==1:
        raise ValueError('No adjacent headland pass available for spiral')
    # Same boundary edge on every ring; choose a feasible seam and entry jointly.
    # On each pass the seam runs from the end of a near-complete lap into a
    # forward S-shift; there is no connector search between passes.
    candidates=[]
    n=len(poly)
    core=offset_ring(poly,depth+margin)
    for edge_index in range(n):
        for fraction in (.35,.5,.65):
            shifts=[]; entry_points=[]; exit_points=[]; good=True
            for k in range(len(rings)-1):
                inner,inner_edges=rings[k]; outer,outer_edges=rings[k+1]
                ie=inner_edges[edge_index]; oe=outer_edges[edge_index]
                ia,ib=inner[ie[0]],inner[ie[1]]
                oa,ob=outer[oe[0]],outer[oe[1]]
                h=G.angle(ia,ib)[0]; oh=G.angle(oa,ob)[0]
                if abs(difference(h,oh))>0.75: good=False; break
                length=G.distancebet(ia,ib)
                # d is measured between adjacent offset guidance lines.
                lateral=offsets[len(offsets)-k-1]-offsets[len(offsets)-k-2]
                try:
                    forward=smooth_shift_length(lateral,radius)
                except ValueError:
                    good=False; break
                # Set the shift near the center of the straight, clear of fillets.
                x=length*fraction-forward/2
                if x<max(1.,front_overhang,rear_overhang)+margin or x+forward>length-max(1.,front_overhang,rear_overhang)-margin:
                    good=False; break
                b=point_on_edge(inner,ie,x)
                # Polygon CCW travels with its exterior on the right.
                side=1 if sign>0 else -1
                shift=s_lane_change(b,h,lateral,radius,side,length=forward)
                c=shift[-1]
                out_len=G.distancebet(oa,ob)
                along=distance_along(oa,oh,c)
                if along<1 or along>out_len-1 or G.distancebet(c,point_on_edge(outer,oe,along))>0.035:
                    good=False; break
                if not footprint_valid(shift,poly,width,vehicle_half_width,front_overhang,rear_overhang):
                    good=False; break
                # No headland-to-headland shift may enter the interior work zone.
                if any(inside(p,core) for p in shift[1:-1]): good=False; break
                shifts.append(shift); exit_points.append(b); entry_points.append(c)
            if not good: continue
            first,edges=rings[0]
            ie=edges[edge_index]
            h=G.angle(first[ie[0]],first[ie[1]])[0]
            # Entry is forward of the exit on the same straight edge.
            b=exit_points[0]; x=distance_along(first[ie[0]],h,b)
            target=point_on_edge(first,ie,x+smooth_shift_length(width,radius))
            if G.distancebet(target,first[ie[1]])<1: continue
            connection=start_connector(pose,heading,target,h,poly,radius,width,
                                       vehicle_half_width,front_overhang,rear_overhang)
            if connection is None: continue
            total=connection[0]+sum(sum(G.distancebet(a,b) for a,b in zip(s,s[1:])) for s in shifts)
            candidates.append((total,connection[1],target,edge_index,shifts,exit_points,entry_points))
    if not candidates:
        raise ValueError('No boundary-safe straight-side spiral seam and initial connector')
    _,initial,entry,edge_index,shifts,exits,entries=min(candidates,key=lambda item:item[0])
    parts=[initial]
    for k,(ring,edges) in enumerate(rings):
        if k<len(shifts):
            path=segment_of_ring(ring,edges[edge_index],entry,exits[k])
            working=densify(path)
            if not footprint_valid(working,poly,width,vehicle_half_width,front_overhang,rear_overhang):
                raise ValueError('Spiral working pass exceeds boundary')
            parts.extend([working,shifts[k]])
            entry=entries[k]
        else:
            path=segment_of_ring(ring,edges[edge_index],entry,entry,full=True)
            working=densify(path)
            if not footprint_valid(working,poly,width,vehicle_half_width,front_overhang,rear_overhang):
                raise ValueError('Outer spiral pass exceeds boundary')
            parts.append(working)
    for a,b in zip(parts,parts[1:]):
        if G.distancebet(a[-1],b[0])>0.01:
            raise ValueError('Disconnected spiral segment')
    return parts
