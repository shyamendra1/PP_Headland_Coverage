from .geodesy import Geodesy as G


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

    sign=1 if G.area_sign(poly)>0 else -1
    for i in range(len(poly)):
        a,b,c=poly[i-1],poly[i],poly[(i+1)%len(poly)]
        if sign*G.difference(G.angle(b,c)[0],G.angle(a,b)[0])>0.5:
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
        raw=G.offset_ring(poly,off)
        ring,edges=G.rounded_ring(raw,radius,with_edges=True)
        if not G.footprint_valid(G.densify(ring+[ring[0]]),poly,width,vehicle_half_width,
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
    core=G.offset_ring(poly,depth+margin)
    for edge_index in range(n):
        for fraction in (.35,.5,.65):
            shifts=[]; entry_points=[]; exit_points=[]; good=True
            for k in range(len(rings)-1):
                inner,inner_edges=rings[k]; outer,outer_edges=rings[k+1]
                ie=inner_edges[edge_index]; oe=outer_edges[edge_index]
                ia,ib=inner[ie[0]],inner[ie[1]]
                oa,ob=outer[oe[0]],outer[oe[1]]
                h=G.angle(ia,ib)[0]; oh=G.angle(oa,ob)[0]
                if abs(G.difference(h,oh))>0.75: good=False; break
                length=G.distancebet(ia,ib)
                # d is measured between adjacent offset guidance lines.
                lateral=offsets[len(offsets)-k-1]-offsets[len(offsets)-k-2]
                try:
                    forward=G.smooth_shift_length(lateral,radius)
                except ValueError:
                    good=False; break
                # Set the shift near the center of the straight, clear of fillets.
                x=length*fraction-forward/2
                if x<max(1.,front_overhang,rear_overhang)+margin or x+forward>length-max(1.,front_overhang,rear_overhang)-margin:
                    good=False; break
                b=G.point_on_edge(inner,ie,x)
                # Polygon CCW travels with its exterior on the right.
                side=1 if sign>0 else -1
                shift=G.s_lane_change(b,h,lateral,radius,side,length=forward)
                c=shift[-1]
                out_len=G.distancebet(oa,ob)
                along=G.distance_along(oa,oh,c)
                if along<1 or along>out_len-1 or G.distancebet(c,G.point_on_edge(outer,oe,along))>0.035:
                    good=False; break
                if not G.footprint_valid(shift,poly,width,vehicle_half_width,front_overhang,rear_overhang):
                    good=False; break
                # No headland-to-headland shift may enter the interior work zone.
                if any(G.inside(p,core) for p in shift[1:-1]): good=False; break
                shifts.append(shift); exit_points.append(b); entry_points.append(c)
            if not good: continue
            first,edges=rings[0]
            ie=edges[edge_index]
            h=G.angle(first[ie[0]],first[ie[1]])[0]
            # Entry is forward of the exit on the same straight edge.
            b=exit_points[0]; x=G.distance_along(first[ie[0]],h,b)
            target=G.point_on_edge(first,ie,x+G.smooth_shift_length(width,radius))
            if G.distancebet(target,first[ie[1]])<1: continue
            connection=G.start_connector(pose,heading,target,h,poly,radius,width,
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
            path=G.segment_of_ring(ring,edges[edge_index],entry,exits[k])
            working=G.densify(path)
            if not G.footprint_valid(working,poly,width,vehicle_half_width,front_overhang,rear_overhang):
                raise ValueError('Spiral working pass exceeds boundary')
            parts.extend([working,shifts[k]])
            entry=entries[k]

        else:
            path=G.segment_of_ring(ring,edges[edge_index],entry,entry,full=True)
            working=G.densify(path)
            if not G.footprint_valid(working,poly,width,vehicle_half_width,front_overhang,rear_overhang):
                raise ValueError('Outer spiral pass exceeds boundary')
            parts.append(working)
    for a,b in zip(parts,parts[1:]):
        if G.distancebet(a[-1],b[0])>0.01:
            raise ValueError('Disconnected spiral segment')
    return parts
