"""Headland routing: join a reachable pass, move inward near corners, then spiral outward.
Existing Geodesy geometry and vehicle checks are retained.
"""
from .geodesy import Geodesy as G


def _section(ring, edge, start, end, lap=False):
    """Forward ring section, allowing one wrap at the seam."""
    i,j=edge
    h=G.angle(ring[i],ring[j])[0]
    a=G.distance_along(ring[i],h,start)
    b=G.distance_along(ring[i],h,end)
    if not lap and b>a+0.02:
        return [start,end]
    out=[start]
    k=j
    while True:
        out.append(ring[k])
        k=(k+1)%len(ring)
        if k==i: break
    out.extend([ring[i],end])
    return out


def _entry_section(ring, edges, entry_edge, seam_edge, start, end):
    if entry_edge==seam_edge:
        return _section(ring,edges[seam_edge],start,end)
    out=[start]
    k=edges[entry_edge][1]
    target=edges[seam_edge][0]
    while True:
        out.append(ring[k])
        if k==target: break
        k=(k+1)%len(ring)
    out.append(end)
    return out


def _shift(source, dest, edge_index, width, radius, side, boundary,
           vehicle_half_width, front, rear, core, margin):
    """Find a valid shift as late as possible before the next corner."""
    ring,edges=source; other,other_edges=dest
    ie=edges[edge_index]; oe=other_edges[edge_index]
    a,b=ring[ie[0]],ring[ie[1]]
    c,d=other[oe[0]],other[oe[1]]
    h=G.angle(a,b)[0]; oh=G.angle(c,d)[0]
    if abs(G.difference(h,oh))>0.75: return None
    try: run=G.smooth_shift_length(width,radius)
    except ValueError: return None
    safe=max(1.,front,rear)+margin
    length=G.distancebet(a,b)
    other_length=G.distancebet(c,d)
    # Both straight portions must accommodate the complete shift.
    x=min(length,other_length)-run-safe
    for retreat in (0.,.5,1.,2.,4.,8.,12.,20.):
        along=x-retreat
        if along<safe: continue
        start=G.point_on_edge(ring,ie,along)
        path=G.s_lane_change(start,h,width,radius,side,length=run)
        end=path[-1]
        dest_along=G.distance_along(c,oh,end)
        if not safe<=dest_along<=other_length-safe: continue
        if G.distancebet(end,G.point_on_edge(other,oe,dest_along))>.05: continue
        if not G.footprint_valid(path,boundary,width,vehicle_half_width,front,rear): continue
        if any(G.inside(p,core) for p in path[1:-1]): continue
        return start,end,path
    return None


def generate_headland_coverage(interior,boundary,width,radius,wheelbase,
                               vehicle_width=None,front_overhang=0,rear_overhang=0,
                               margin=0.05):
    if len(interior)<2 or min(width,radius,wheelbase)<=0:
        raise ValueError('Invalid path or vehicle dimensions')
    if vehicle_width is not None and vehicle_width<=0: raise ValueError('Invalid vehicle width')
    if min(front_overhang,rear_overhang)<0: raise ValueError('Negative overhang')
    poly=[list(e[0]) for e in boundary]
    if len(poly)>1 and G.distancebet(poly[0],poly[-1])<.01: poly.pop()
    if len(poly)<3: raise ValueError('Invalid field boundary')
    sign=1 if G.area_sign(poly)>0 else -1
    for i in range(len(poly)):
        a,b,c=poly[i-1],poly[i],poly[(i+1)%len(poly)]
        if sign*G.difference(G.angle(b,c)[0],G.angle(a,b)[0])>.5:
            raise ValueError('Concave field requires topology-aware offset planning')
    half=(vehicle_width or width)/2
    depth=width+radius
    offsets=[]; off=max(width/2,half)+margin
    while off<=depth+width/2+1e-9:
        offsets.append(off); off+=width
    if len(offsets)<2: raise ValueError('At least two headland passes required')
    rings=[]
    for off in reversed(offsets):
        raw=G.offset_ring(poly,off)
        ring,edges=G.rounded_ring(raw,radius,with_edges=True)
        if not G.footprint_valid(G.densify(ring+[ring[0]]),poly,width,half,
                                 front_overhang,rear_overhang):
            raise ValueError('Headland loop exceeds field boundary')
        rings.append((ring,edges))
    pose=list(interior[-1])
    prev=next((p for p in reversed(interior[:-1]) if G.distancebet(p,pose)>.01),None)
    if prev is None: raise ValueError('Cannot determine interior heading')
    heading=G.angle(prev,pose)[0]
    core=G.offset_ring(poly,depth+margin)
    side=1 if sign>0 else -1
    n=len(rings)
    # Independently choose corner seams for inward and outward movements.
    inward={};outward={}
    for k in range(1,n):
        options=[(e,s) for e in range(len(poly)) if
                 (s:=_shift(rings[k],rings[k-1],e,width,radius,-side,poly,half,
                            front_overhang,rear_overhang,core,margin)) is not None]
        if options: inward[k]=options
    for k in range(n-1):
        options=[(e,s) for e in range(len(poly)) if
                 (s:=_shift(rings[k],rings[k+1],e,width,radius,side,poly,half,
                            front_overhang,rear_overhang,core,margin)) is not None]
        if options: outward[k]=options
    if len(outward)!=n-1:
        raise ValueError('No turning-radius-safe near-corner shift between some headland passes')
    # Nearest feasible entry: evaluate ALL straight sides on ALL reachable rings.
    # No artificial intersection test against the entire completed coverage route:
    # it contains turn arcs and overlapping segments, and a legitimate departure
    # may intersect them. Instead check the footprint and interior-zone exit.
    entries=[]
    for k,(ring,edges) in enumerate(rings):
        if any(i not in inward for i in range(1,k+1)): continue
        for e,edge in enumerate(edges):
            a,b=ring[edge[0]],ring[edge[1]]
            h=G.angle(a,b)[0]; length=G.distancebet(a,b)
            safe=max(1.,front_overhang,rear_overhang)+margin
            for f in (.1,.2,.35,.5,.65,.8,.9):
                x=length*f
                if not safe<x<length-safe: continue
                target=G.point_on_edge(ring,edge,x)
                result=G.start_connector(pose,heading,target,h,poly,radius,width,half,
                                         front_overhang,rear_overhang)
                if result is None: continue
                connector=result[1]
                # Once it enters the headland band it cannot return to the core.
                left=False; bad=False
                for p in connector:
                    if not G.inside(p,core): left=True
                    elif left: bad=True;break
                if bad: continue
                entries.append((result[0],k,e,target,connector))
    if not entries:
        raise ValueError('No footprint-safe Dubins entry to a headland pass; check final interior pose and radius')
    _,k,entry_edge,entry,connector=min(entries,key=lambda c:c[0])
    parts=[connector]
    def add_ring(idx,edge_a,edge_b,start,end,lap=False):
        ring,edges=rings[idx]
        if edge_a==edge_b:
            route=_section(ring,edges[edge_b],start,end,lap)
        else:
            route=_entry_section(ring,edges,edge_a,edge_b,start,end)
        route=G.densify(route)
        if not G.footprint_valid(route,poly,width,half,front_overhang,rear_overhang):
            raise ValueError('Headland working pass exceeds field boundary')
        parts.append(route)
    # Follow entered pass toward a corner, shift inward one pass at a time.
    first=True
    while k>0:
        options=inward[k]
        # Choose the first reachable corner in forward ring travel.
        ring,edges=rings[k]
        def forward_distance(option):
            e,shift=option
            start=shift[0]
            if e==entry_edge:
                h=G.angle(ring[edges[e][0]],ring[edges[e][1]])[0]
                a=G.distance_along(ring[edges[e][0]],h,entry)
                b=G.distance_along(ring[edges[e][0]],h,start)
                if b>a: return b-a
            # Other sides require following the ring; approximate ordering.
            return sum(G.distancebet(a,b) for a,b in zip(
                _entry_section(ring,edges,entry_edge,e,entry,start),
                _entry_section(ring,edges,entry_edge,e,entry,start)[1:]))
        seam,shift=min(options,key=forward_distance)
        start,end,path=shift
        add_ring(k,entry_edge,seam,entry,start)
        parts.append(path)
        entry=end;entry_edge=seam;k-=1
    # Inner-to-outer, almost a full lap on each pass, switching near a corner.
    for k in range(n-1):
        options=outward[k]
        # Prefer the same corner when possible; otherwise follow ring to next.
        seam,shift=min(options,key=lambda o:(o[0]-entry_edge)%len(poly))
        start,end,path=shift
        add_ring(k,entry_edge,seam,entry,start,lap=(entry_edge==seam))
        parts.append(path)
        entry=end;entry_edge=seam
    ring,edges=rings[-1]
    add_ring(n-1,entry_edge,entry_edge,entry,entry,lap=True)
    for a,b in zip(parts,parts[1:]):
        if G.distancebet(a[-1],b[0])>.01:
            raise ValueError('Disconnected headland route')
    return parts
