import json
from math import atan2, radians, cos, sin, asin, sqrt , degrees, acos, pi, tan
import numpy as np
from Utils.helper.geodesy import Geodesy
from Utils.helper.turn_generation import GenerateTurn
from Utils.helper.generate_headland import GenerateHeadland
from Utils.helper.headland_coverage import generate_headland_coverage
from Utils.helper.geofence import Geofence
from bisect import bisect_left, bisect_right
from math import ceil

class Path_plan:
    def __init__(self, gcp, save_path, Application_width,turning_radius,tractor_wheelbase,
                 vehicle_width=None, front_overhang=0, rear_overhang=0):
        """
        :param gcp- gcp pooints of path or boundary
        """
        self.gcp = gcp
        self.savepath=save_path
        self.Application_width=Application_width
        self.turning_radius=turning_radius
        self.tractor_wheelbase=tractor_wheelbase
        self.vehicle_width=vehicle_width
        self.front_overhang=front_overhang
        self.rear_overhang=rear_overhang
        self.turns=GenerateTurn()   
        self.geofence = Geofence()

        
    def path(self):
        tp, headland= self.path_planning(self.gcp,self.Application_width,self.turning_radius,self.tractor_wheelbase)
        self.save_path(tp,headland)
        
        return tp,headland

    def save_path_txt(self, data):
        f = open(self.save_path, 'w')
        for item in data:
            f.write(str(item[0])+","+str(item[1])+"\r\n")
        f.close()
        print("path data stored to file in data/path_points.txt")
    
    def save_path(self, path_points,headland):
        data = {
            "farm_boundary": self.gcp,
            "Application_width": self.Application_width,
            "Turning_radius":self.turning_radius,
            "Tractor_wheelbase": self.tractor_wheelbase,
            "path_points":path_points,
            "headland":headland
        }

       
        with open(self.savepath, "w") as file:
            json.dump(data, file, indent=4)

        #print("Data saved to ",self.savepath)

    def rotate(self,track):
        
        xyz=[]
        if len(track)>1:
            for i in range(0,len(track)):
                xyz.append(track[(len(track)-1)-i])
         
        return xyz
   
    

    #------------------------------------------------------------------------------------------LOC


    def track(self,gcp_1,gcp_2,scale_div): 
        plot_pt = list()
        plot_pt.append(gcp_1)

        delta_L = radians(gcp_2[1] - gcp_1[1])
        dist = Geodesy.haversine(gcp_1[0],gcp_1[1],gcp_2[0],gcp_2[1])
        
        lat1=radians(gcp_1[0])
        lon1=radians(gcp_1[1])
        lat2=radians(gcp_2[0])
        lon2=radians(gcp_2[1])
        
        X = cos(lat2) * sin(delta_L)
        Y = cos(lat1) * sin(lat2) - sin(lat1) * cos(lat2) * cos(delta_L)
        beta = degrees(atan2(X,Y))

        if beta >= 0:
            final_bearing = beta
        else:
            final_bearing = 360 + beta

        earth_radius = 6378100
        data_div = scale_div
        number_pts = int((dist) / data_div)

        for i in range(0,number_pts):
            angular_dist = data_div/earth_radius
            new_lat = degrees(asin(sin(lat1) * cos(angular_dist) + cos(lat1)*sin(angular_dist)*cos(radians(beta))))
            new_long = gcp_1[1] + degrees(atan2(sin(radians(beta))*sin(angular_dist)*cos(lat1),cos(angular_dist)-sin(lat1)*sin(radians(new_lat))))
            plot_pt.append([new_lat,new_long]) 
            data_div = data_div + scale_div
        plot_pt.append(gcp_2)
        return plot_pt,dist,final_bearing

        
    def arange_tracks(self, lista, m):
        chunks = [lista[i:i+m] for i in range(0, len(lista), m)]
       
        if len(chunks) > 1 and len(chunks[-1]) < m:
            chunks[-2].extend(chunks[-1])
            chunks.pop() 
        
        return chunks

    def remove_duplicates(self, data):

        seen = set()
        result = []

        for item in data:

            p1 = tuple(item["pt2"])
            p2 = tuple(item["pt1"])

            key = (p1, p2)

            if key not in seen:

                seen.add(key)

                result.append(item)

        return result


    def angle_diff(self,a,b):
        return abs((a-b+180)%360-180)
    
    def angle_diff1(self,a,b):
        return ((a-b+180)%360-180)


    def calculate_coverage_latlon(
        path_parts,
        gcp,
        application_width,
        cell_size=0.25,
        max_cells=1_000_000,
    ):
        """
        path_parts: final_track BEFORE flattening:
                    [[track_start, track_end], [turn_point, ...], ...]
        gcp:        boundary edges in your existing format.
        All points remain [latitude, longitude].
        Areas are returned in square metres.

        Assumes the implement is active on both tracks and turns.
        """

        boundary = [edge[0] for edge in gcp]

        def inside_polygon(point, polygon):
            lat, lon = point
            inside = False

            for i in range(len(polygon)):
                lat1, lon1 = polygon[i]
                lat2, lon2 = polygon[(i + 1) % len(polygon)]

                if (lat1 > lat) != (lat2 > lat):
                    crossing_lon = lon1 + ((lat - lat1) * (lon2 - lon1) / (lat2 - lat1))
                    if lon < crossing_lon:
                        inside = not inside

            return inside

        # Build a latitude/longitude grid. Geodesy.points supplies
        # approximate degree increments for the requested metre spacing.
        south = min(p[0] for p in boundary)
        north = max(p[0] for p in boundary)
        west = min(p[1] for p in boundary)
        east = max(p[1] for p in boundary)

        mid_lat = (south + north) / 2
        mid_lon = (west + east) / 2

        lat_step = abs(
            Geodesy.points([south, mid_lon], cell_size, 0)[0] - south
        )
        lon_step = abs(
            Geodesy.points([mid_lat, west], cell_size, 90)[1] - west
        )

        if lat_step == 0 or lon_step == 0:
            raise ValueError("cell_size is too small for these coordinates")

        rows = max(1, ceil((north - south) / lat_step))
        cols = max(1, ceil((east - west) / lon_step))

        if rows * cols > max_cells:
            raise ValueError("Too many grid cells; increase cell_size")

        latitudes = [
            south + (r + 0.5) * lat_step for r in range(rows)
        ]
        longitudes = [
            west + (c + 0.5) * lon_step for c in range(cols)
        ]

        field_cells = set()
        for r, lat in enumerate(latitudes):
            for c, lon in enumerate(longitudes):
                if inside_polygon([lat, lon], boundary):
                    field_cells.add((r, c))

        # Measure each row's cell area geodesically because the physical
        # area of a latitude/longitude cell varies with latitude.
        row_cell_area = []
        for lat in latitudes:
            cell = [
                [lat - lat_step / 2, west],
                [lat - lat_step / 2, west + lon_step],
                [lat + lat_step / 2, west + lon_step],
                [lat + lat_step / 2, west],
            ]
            row_cell_area.append(abs(Geodesy.area_of(cell)))

        # Join connected track/turn parts into continuous paths. Do not
        # invent coverage across a missing or disconnected turn.
        paths = []

        for part in path_parts:
            cleaned = []

            for point in part:
                point = list(point)
                if (
                    not cleaned
                    or Geodesy.distancebet(cleaned[-1], point) > 1e-6
                ):
                    cleaned.append(point)

            if len(cleaned) < 2:
                continue

            if (
                paths
                and Geodesy.distancebet(paths[-1][-1], cleaned[0]) < 0.01
            ):
                paths[-1].extend(cleaned[1:])
            else:
                paths.append(cleaned)

        if not paths:
            raise ValueError("No usable track or turn segments")

        def cells_inside_quad(quad):
            min_lat = min(p[0] for p in quad)
            max_lat = max(p[0] for p in quad)
            min_lon = min(p[1] for p in quad)
            max_lon = max(p[1] for p in quad)

            r0 = bisect_left(latitudes, min_lat)
            r1 = bisect_right(latitudes, max_lat)
            c0 = bisect_left(longitudes, min_lon)
            c1 = bisect_right(longitudes, max_lon)

            result = set()

            for r in range(r0, r1):
                for c in range(c0, c1):
                    key = (r, c)

                    if key not in field_cells:
                        continue

                    if inside_polygon(
                        [latitudes[r], longitudes[c]], quad
                    ):
                        result.add(key)

            return result

        visits = {}  # (row, col) -> number of separate entries

        # Small movements are important on turns. Otherwise a single
        # large quadrilateral can conceal an exit and later re-entry.
        max_movement = min(cell_size / 2, application_width / 8)

        for path in paths:
            previous_cells = set()

            # Heading at each waypoint. The intermediate heading uses
            # neighbouring points to avoid an abrupt implement rotation.
            headings = []

            for i in range(len(path)):
                if i == 0:
                    start, end = path[0], path[1]
                elif i == len(path) - 1:
                    start, end = path[-2], path[-1]
                else:
                    start, end = path[i - 1], path[i + 1]

                    if Geodesy.distancebet(start, end) < 1e-6:
                        start, end = path[i], path[i + 1]

                headings.append(Geodesy.angle(start, end)[0])

            for i in range(len(path) - 1):
                start = path[i]
                end = path[i + 1]
                distance = Geodesy.distancebet(start, end)

                if distance < 1e-6:
                    continue

                travel_bearing = Geodesy.angle(start, end)[0]
                steps = max(1, ceil(distance / max_movement))

                # An implement line has the same orientation after 180
                # degrees. Choose the shorter rotation of that line.
                heading_change = (
                    (headings[i + 1] - headings[i] + 90) % 180
                ) - 90

                def implement_ends(fraction):
                    centre = Geodesy.points(
                        start,
                        distance * fraction,
                        travel_bearing,
                    )
                    heading = headings[i] + heading_change * fraction
                    half_width = application_width / 2

                    left = Geodesy.points(
                        centre, half_width, heading - 90
                    )
                    right = Geodesy.points(
                        centre, half_width, heading + 90
                    )
                    return left, right

                left0, right0 = implement_ends(0.0)

                for step in range(1, steps + 1):
                    fraction = step / steps
                    left1, right1 = implement_ends(fraction)

                    swept_quad = [
                        left0,
                        left1,
                        right1,
                        right0,
                    ]
                    current_cells = cells_inside_quad(swept_quad)

                    # Count only entries. Remaining in a cell across
                    # adjacent movements is still the same visit.
                    for cell in current_cells - previous_cells:
                        visits[cell] = visits.get(cell, 0) + 1

                    # If a cell is absent now, it has been exited.
                    # Encountering it later counts as another visit.
                    previous_cells = current_cells
                    left0, right0 = left1, right1

        field_area = sum(row_cell_area[r] for r, _ in field_cells)
        covered_area = sum(row_cell_area[r] for r, _ in visits)

        overlapped_area = sum(
            row_cell_area[r]
            for (r, c), count in visits.items()
            if count >= 2
        )

        redundant_area = sum(
            (count - 1) * row_cell_area[r]
            for (r, c), count in visits.items()
            if count >= 2
        )

        return {
            "field_area_m2": field_area,
            "covered_area_m2": covered_area,
            "overlapped_area_m2": overlapped_area,
            "redundant_application_m2": redundant_area,
            "uncovered_area_m2": max(0.0, field_area - covered_area),
            "coverage_percent": (
                100 * covered_area / field_area if field_area else 0.0
            ),
        }
        
    def path_planning(self,gcp,Application_width,turning_radius,tractor_wheelbase):
    
        #define variables 
        final_track=[]
        filt_side=[]
        sides=[]
        sides_k=[]
        trak=[]
        green=[]
        inf_data={}
        blue=[]
        trakk=[]
        defa=[]
        turnss=3
        boundary=[]
        for i in gcp:
            boundary.append(i[0])
        
        polygon=[]
        for lo in range(0,len(gcp)):
            gcp_1 = gcp[lo][0]
            gcp_2 = gcp[lo][1]
            polygon.append(gcp_1)
            dist_data = Geodesy.distancebet(gcp_1,gcp_2)
            inf_data[((gcp_1[0],gcp_1[1]),(gcp_2[0],gcp_2[1]))]=(dist_data)
      
        
        area= Geodesy.area_of(polygon)
        print(f"===========================")
        print(f"Area = {area/10000:.3f} ha")   
        coord = (max(inf_data, key=inf_data.get))
        
        lis=list(coord[0])
        coor=[]
        coor.append(lis)
        lis=list(coord[1])
        coor.append(lis)

        long_pts,long_dist,long_bearing = self.track(coord[0],coord[1],1)
        inf_data.clear()

        m=gcp.index(coor)
        
        gcpp=[]
        gcpp=(gcp[m:len(gcp)]).copy()
        gcpp.extend(gcp[:m+1])

        a = GenerateHeadland(long_bearing, Application_width, turning_radius)    
        #generate headland
        
        h_gcpp= a.gen_headland(gcpp)
        headland=[]
        for i in h_gcpp:
            headland.append(i[0])

        for lo in range(0,len(h_gcpp)):
            gcp_1 = h_gcpp[lo][0]
            gcp_2 = h_gcpp[lo][1]
            dist_data = Geodesy.distancebet(gcp_1,gcp_2)
            inf_data[((gcp_1[0],gcp_1[1]),(gcp_2[0],gcp_2[1]))]=(dist_data)
        
        coord = (max(inf_data, key=inf_data.get))    
        long_pts,long_dist,long_bearing = self.track(coord[0],coord[1],1)
        dis=Application_width/2
        #dis=0
        track_point={}
        point=[]
        k=0
        for n in inf_data:
            try:
                if n == coord:
                    continue
            
                theta, th=Geodesy.angle(n[0],n[1])
                delta=abs(long_bearing-theta)
                delta=min(delta,360-delta)
                
                diss=dis/sin(radians(delta))
                angular_dist=diss/6378100
            
                A_lat=degrees(asin(sin(radians(n[0][0])) * cos(angular_dist) + cos(radians(n[0][0]))*sin(angular_dist)*cos(radians(theta))))    
                A_long= n[0][1] + degrees(atan2(sin(radians(theta))*sin(angular_dist)*cos(radians(n[0][0])),cos(angular_dist)-sin(radians(n[0][0]))*sin(radians(A_lat))))
                point.append([A_lat,A_long])
                
                
                p=abs(Application_width/sin(radians(delta)))
                pok,nok,gok = self.track([point[0][0],point[0][1]],n[1],p)
                po,no,go = self.track(n[0],n[1],0.05)

                d=Geodesy.distancebet(pok[len(pok)-1],pok[len(pok)-2])
                
                #print("this dist : ", d,p)
                if d<p:
                    pok.pop()
                    dis=Application_width-d*abs(sin(radians(delta)))
                for pt in pok:

                    track_point = {
                        "point": pt,
                        "headland": n
                        
                    }

                    green.append(track_point)
                
                for pt in po:
                    track_point = {
                        "point": pt,
                        "headland": n
                    }
                    blue.append(track_point)
                point.clear()
                k=k+1
            except:
                pass
        
        #return green, h_gcpp
        '''for k in blue:
            for h in k:
                sides.append(h)'''
                   
        '''for k in green:
            for h in k:               
                sides_k.append(h)    

        '''
        '''z_in=[]
        defa =[]         
        for i in range(len(sides_k)):
            best_dt = None
            min_diff = float('inf')
            for k in range(len(sides)):
                z_out = sides[k]
                sh, sh_dis = Geodesy.angle(z_out, sides_k[i])
                diff = abs(self.angle_diff(sh, long_bearing))
                if diff <= 0.3 and diff < min_diff:
                    min_diff = diff
                    best_dt = [z_out, sides_k[i]]
            if best_dt is not None and Geodesy.distancebet(best_dt[0],best_dt[1])>2*tractor_wheelbase:
                filt_side.append(best_dt)

        defa =[]
        
        defa = self.remove_duplicates(filt_side)'''

        sides=blue
        sides_k = green
        k=0
        for track_pt in sides_k:
            best_dt = None
            min_diff = float('inf')
            pt = track_pt["point"]
            
            for z_out in sides:
                
                sh, sh_dis = Geodesy.angle(pt,z_out["point"])
                diff = abs(self.angle_diff(sh,long_bearing))
                
                if diff <= 0.3 and diff < min_diff:
                    
                    min_diff = diff
                    best_dt = {
                        "pt2": z_out["point"],
                        "pt1": pt,
                        "h1": track_pt["headland"],
                        "h2" : z_out["headland"]
                    }
                    
       
        
            if ( best_dt is not None and Geodesy.distancebet(best_dt["pt2"],best_dt["pt1"]) > 2 * tractor_wheelbase ):
                
                best_dt["index"]=k
                filt_side.append(best_dt)
                k+=1

        # ---------------------------------------------------------
        # REMOVE DUPLICATES
        # ---------------------------------------------------------
        
        defa = self.remove_duplicates(filt_side)       
        trakk=[]
           
        #return defa, h_gcpp
        
        trakk=defa
        trakk=trakk[:]      

        number_of_skips= int((2*self.turning_radius +self.tractor_wheelbase )/(self.Application_width)) +1
        
        # number_of_skips = 6

        skip_factor = number_of_skips*2-1
          
        result = self.arange_tracks(trakk, skip_factor)
        
        list0=[]
        list1=[]
        count=0

        for i in result:
            if len(i)%2==0:
                k=int(len(i)/2)
            else:
                k=int(len(i)/2)+1

            for j in range(0,k): 
                try:
                    trak.append(i[j])
                    try:
                        if count%2==0:    
                            list0.append(trakk.index(i[j]))
                            list0.append(trakk.index(i[j+k]))
                        else:
                            list1.append(trakk.index(i[j]))
                            list1.append(trakk.index(i[j+k]))
                    except:
                        pass
                    trak.append(i[j+k])
                except:
                    pass
            count+=1
        
        b=GenerateTurn()  
        #long_bearing
        for i in range(0,len(trak)):
            try:
                if i in list0:
                    if i%2==0:

                        final_track.append([trak[i]["pt1"],trak[i]["pt2"]])
                        
                        #find angle between path bearing and headland
                        
                        delta_angle_t1 = Geodesy.angle(trak[i]["h2"][0], trak[i]["h2"][1] )[0]
                        diff = (self.angle_diff1(delta_angle_t1,long_bearing))
                        
                        #angl = Geodesy.angle(trak[i]["pt1"],trak[i]["pt2"])[0]
                        th = 90 - diff
                        w = abs(Application_width * tan(radians(th)))
                        
                        #case 1: add to current track
                        
                        if diff > 90 :
                            new_pt=Geodesy.points(trak[i]["pt2"], w, long_bearing)
                            
                            #final_track.append(new_pt)
                            final_track.append(b.flatturn(trak[i]["pt2"],trak[i+1]["pt2"],turning_radius,1,long_bearing))
                            
                        #add extra distance to next track
                        else:
                            new_pt=Geodesy.points(trak[i+1]["pt2"], w, long_bearing)
                            final_track.append(b.flatturn(trak[i]["pt2"],trak[i+1]["pt2"],turning_radius,1,long_bearing))                           
                            #final_track.append(new_pt)
                        
                    if i%2==1:
                        
                        final_track.append([trak[i]["pt2"],trak[i]["pt1"]])
                        
                        #find angle between path bearing and headland
                        
                        delta_angle_t1 = Geodesy.angle(trak[i]["h1"][0], trak[i]["h1"][1] )[0]
                        diff = (self.angle_diff1(delta_angle_t1,long_bearing))
                        
                        angl = Geodesy.angle(trak[i]["pt2"],trak[i]["pt1"])[0]
                        th = 90 - diff
                        w = abs(Application_width * tan(radians(th)))
                        
                        #case 1: add to current track
                        if diff > 90 :
                            new_pt=Geodesy.points(trak[i]["pt1"], w, angl)
                            final_track.append(b.flatturn(trak[i]["pt1"],trak[i+1]["pt1"],turning_radius,1,angl))
                        #add extra distance to next track
                        else:
                            new_pt=Geodesy.points(trak[i+1]["pt1"], w, angl)
                            final_track.append(b.flatturn(trak[i]["pt1"],trak[i+1]["pt1"],turning_radius,1,angl))       
                        #final_track.append(self.rotate(b.flatturn(trak[i+1][0],trak[i][0],turning_radius)))
                        

                if i in list1:
                    if i%2==0:
                        final_track.append([trak[i]["pt1"],trak[i]["pt2"]])
                        #find angle between path bearing and headland
                        
                        delta_angle_t1 = Geodesy.angle(trak[i]["h2"][0], trak[i]["h2"][1] )[0]
                        diff = (self.angle_diff1(delta_angle_t1,long_bearing))
                        
                        #angl = Geodesy.angle(trak[i]["pt1"],trak[i]["pt2"])[0]
                        th = 90 - diff
                        w = abs(Application_width * tan(radians(th)))

                        #case 1: add to current track
                        if diff >90 :
                            new_pt=Geodesy.points(trak[i+1]["pt2"], w, long_bearing)
                            final_track.append(b.flatturn(trak[i]["pt2"],trak[i+1]["pt2"],turning_radius,1,long_bearing))
                        #add extra distance to next track
                        else:
                            new_pt=Geodesy.points(trak[i]["pt2"], w, long_bearing)
                            final_track.append(b.flatturn(trak[i]["pt2"],trak[i+1]["pt2"],turning_radius,1,long_bearing)   ) 
                          
                    if i%2==1:
                        final_track.append([trak[i]["pt2"],trak[i]["pt1"]])
                        
                        #find angle between path bearing and headland
                        
                        delta_angle_t1 = Geodesy.angle(trak[i]["h1"][0], trak[i]["h1"][1] )[0]
                        diff = (self.angle_diff1(delta_angle_t1,long_bearing))
                        
                        angl = Geodesy.angle(trak[i]["pt2"],trak[i]["pt1"])[0]
                        th = 90 - diff
                        w = abs(Application_width * tan(radians(th)))
                        
                        #case 1: add to current track
                        if diff > 90 :
                            new_pt=Geodesy.points(trak[i+1]["pt1"], w, angl)
                            final_track.append(b.flatturn(trak[i]["pt1"],trak[i+1]["pt1"],turning_radius,1,angl))
                        #add extra distance to next track
                        else:
                            new_pt=Geodesy.points(trak[i]["pt1"], w, angl)
                            final_track.append(b.flatturn(trak[i]["pt1"],trak[i+1]["pt1"],turning_radius,1,angl)  )     
    
            except:
                pass

        #print(len(final_track))

        final_track = [part for part in final_track if len(part) >= 2]

        interior_parts = final_track[:]
        for previous, following in zip(interior_parts, interior_parts[1:]):
            if Geodesy.distancebet(previous[-1], following[0]) > 0.05:
                raise ValueError("Interior route has a missing/disconnected turn")
        flat_interior = [point for part in interior_parts for point in part]
        headland_parts = generate_headland_coverage(
            flat_interior, gcp, Application_width, turning_radius,
            tractor_wheelbase,
            vehicle_width=getattr(self, "vehicle_width", None),
            front_overhang=getattr(self, "front_overhang", 0),
            rear_overhang=getattr(self, "rear_overhang", 0),
        )
        stats = Path_plan.calculate_coverage_latlon(
            interior_parts + headland_parts,
            gcp, Application_width, cell_size=0.25
        )
        print(f"Covered area: {stats['covered_area_m2'] / 10000:.3f} ha")
        print(f"Uncovered area: {stats['uncovered_area_m2'] / 10000:.3f} ha")
        print(f"Overlapped area: {stats['overlapped_area_m2'] / 10000:.3f} ha")
        print(f"Coverage: {stats['coverage_percent']:.2f}%")
        print(f"===========================")

        flat_track = flat_interior[:]
        for part in headland_parts:
            if Geodesy.distancebet(flat_track[-1], part[0]) >= 0.01:
                raise ValueError("Disconnected headland segment")
            flat_track.extend(part[1:])
        return flat_track,h_gcpp
