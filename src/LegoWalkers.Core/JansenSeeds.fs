namespace LegoWalkers

open System

module JansenSeeds =
    let private unwrap result = Result.defaultWith (Realization.json >> invalidOp) result

    let stockLeg () =
        // Dimensions selected by the stock-socket search, not rounded canonical proportions.
        let point x y = Vec3.create x y 0
        let meet (p: Vec3) (r: float) (q: Vec3) (s: float) =
            let delta = Vec3.subtract q p
            let distance = Vec3.length delta
            let along = (r*r-s*s+distance*distance)/(2.0*distance)
            let axis = Vec3.scale (1.0/distance) delta
            let center = Vec3.add p (Vec3.scale along axis)
            let offset = Vec3.scale (sqrt (r*r-along*along)) (point -axis.Y axis.X)
            [Vec3.add center offset;Vec3.subtract center offset]
        let o,y,z = point 0 0,point -40 -20,point 20 0
        let x = meet z 60.0 y 60.0 |> List.maxBy _.Y
        let w = meet z 80.0 y 60.0 |> List.minBy _.Y
        let v = meet y 40.0 x (sqrt 5200.0) |> List.minBy _.X
        let u = meet v 60.0 w 40.0 |> List.minBy _.X
        let t = meet w 80.0 u (sqrt 8000.0) |> List.minBy _.Y
        let sites = Map.ofList [
            "ground",Map.ofList ["drive",o;"rocker",y]
            "crank",Map.ofList ["root",o;"tip",z]
            "upper-drive",Map.ofList ["crank",z;"rocker",x]
            "lower-drive",Map.ofList ["crank",z;"rocker",w]
            "upper-triangle",Map.ofList ["pivot",y;"drive",x;"knee",v]
            "rocker",Map.ofList ["root",y;"tip",w]
            "shin",Map.ofList ["upper",v;"lower",u]
            "foot-triangle",Map.ofList ["pivot",w;"knee",u;"toe",t]]
        let downward (p: Vec3) = point p.X -p.Y
        let bodies = MotionExamples.jansen.Bodies |> List.map (fun body ->
            let origin = if body.Grounded then Vec3.zero else downward (sites[body.Id][body.Sites.Head.Id])
            {body with Initial={Origin=origin;Angle=0}
                       Sites=body.Sites |> List.map (fun site ->
                           {site with Position=Vec3.subtract (downward (sites[body.Id][site.Id])) origin})})
        {MotionExamples.jansen with Bodies=bodies}

    let walker feet =
        if feet<>4 then invalidArg "feet" "The stock Jansen founder supports exactly four legs."
        let leg = stockLeg ()
        let source = Realization.screen leg 72 |> unwrap
        let phases = Motion.sample source.Graph [0.0;Math.PI] |> Result.defaultWith invalidOp
        let platform,stock = WalkerSeeds.fourBar 4
        let shafts = platform.Transmissions |> List.collect (fun edge -> [edge.Input;edge.Output]) |> Set.ofList
        let bodies = ResizeArray<MotionBody>(platform.Bodies |> List.filter (fun body -> shafts.Contains body.Id)
                                            |> List.map (fun body -> {body with Sites=[Motion.site "root" 0 0]}))
        let ground = platform.Bodies |> List.find _.Grounded
        let groundSites = ResizeArray<MotionSite>(ground.Sites |> List.filter (fun site -> site.Id.StartsWith "bearing-"))
        let hinges = ResizeArray<MotionHinge>(platform.Hinges |> List.filter (fun hinge -> hinge.Id.StartsWith "bearing-"))
        let choices = ResizeArray<WalkerBodyChoice>(stock.Bodies |> List.filter (fun body ->
            body.Body=ground.Id || shafts.Contains body.Body) |> List.map (fun body ->
                {body with Parts=body.Parts |> List.filter (fun part -> not(part.Id.StartsWith "leg-"))}))
        let connections = ResizeArray<WalkerPivotChoice>(stock.Connections |> List.filter (fun pivot -> pivot.Group.StartsWith "bearing-"))
        let outputs = ResizeArray<MotionFoot>()
        let contacts = ResizeArray<WalkerFootChoice>()
        let depths = Map.ofList [
            "ground",-5.0;"crank",15.0;"upper-triangle",15.0;"upper-drive",35.0
            "rocker",35.0;"lower-drive",55.0;"shin",55.0;"foot-triangle",75.0]
        for station in 0..1 do
          for side in 0..1 do
            let prefix = $"jansen-{station}-{side}"
            let name id = $"{prefix}-{id}"
            let shaft = $"shaft-{2+station*4}"
            let input = bodies |> Seq.find (fun body -> body.Id=shaft)
            let frame = phases[(station+side)%2]
            let face,sign = if side=0 then 0.0,-1.0 else 120.0,1.0
            let planar (p: Vec3) = Vec3.add p input.Initial.Origin
            let at depth (p: Vec3) = {planar p with Z=face+sign*depth}
            let owner = function "ground" -> ground.Id | "crank" -> shaft | id -> name id
            let port (p: MotionPort) =
                {Body=owner p.Body;Site=if p.Body="ground" || p.Body="crank" then name p.Site else p.Site}
            for body in leg.Bodies do
                let pose = frame.Poses[body.Id]
                if body.Grounded then
                    for site in body.Sites do
                        if site.Id<>"drive" then
                            groundSites.Add {site with Id=name site.Id;Position=planar site.Position}
                elif body.Id="crank" then
                    let index = bodies |> Seq.findIndex (fun body -> body.Id=shaft)
                    let local (p: Vec3) =
                        Rotation.apply (Rotation.aroundZ -input.Initial.Angle) (Motion.transform pose p)
                    let sites = body.Sites |> List.map (fun site -> {Id=name site.Id;Position=local site.Position})
                    bodies[index] <- {bodies[index] with Sites=bodies[index].Sites @ sites}
                else
                    bodies.Add {body with Id=owner body.Id;Initial={pose with Origin=planar pose.Origin}}
                let part =
                    match body.Id with
                    | "ground" | "upper-triangle" | "foot-triangle" -> "32526.dat"
                    | "crank" -> "6632.dat"
                    | _ -> "32316.dat"
                let points = body.Sites |> List.map (fun site -> at depths[body.Id] (Motion.transform pose site.Position))
                let position,rotation =
                    Catalog.fitPlanarPart part (Vec3.create 0 0 sign) points
                    |> List.tryFind (fun (position,rotation) ->
                        body.Id<>"crank" || (Catalog.get part).Ports |> List.exists (fun socket ->
                            socket.Kind=AxleHole && Vec3.distance points.Head
                                (Vec3.add position (Rotation.apply rotation socket.Position))<1e-6))
                    |> Option.defaultWith (fun () -> invalidOp $"No stock socket fit for Jansen body {body.Id}.")
                let placement: WalkerPlacement =
                    {Id=name ("part-"+body.Id);Part=part;Color=if body.Id="crank" then 14 else 71
                     Position=position;Rotation=rotation}
                let id = owner body.Id
                match choices |> Seq.tryFindIndex (fun choice -> choice.Body=id) with
                | Some index -> choices[index] <- {choices[index] with Parts=choices[index].Parts @ [placement]}
                | None -> choices.Add {Body=id;Parts=[placement]}
                if body.Id="foot-triangle" then
                    contacts.Add {Foot=prefix;Part=placement.Id;Depth=points.Head.Z;AdditionalContacts=None}
            let groups = [
                "crank",["crank-upper";"crank-lower"]
                "ground",["upper-bearing";"rocker-bearing"]
                "lower",["lower-drive";"lower-rocker"]
                "upper",["upper-drive"]
                "upper-knee",["upper-knee"]
                "lower-knee",["lower-knee"]]
            for hinge in leg.Hinges do
                if hinge.Id<>"drive-bearing" then hinges.Add {Id=name hinge.Id;A=port hinge.A;B=port hinge.B}
            for group,ids in groups do
                let selected = leg.Hinges |> List.filter (fun hinge -> List.contains hinge.Id ids)
                let members = selected |> List.collect (fun hinge -> [hinge.A.Body;hinge.B.Body]) |> List.distinct
                let low = members |> List.map (fun body -> depths[body]-Catalog.socketHalfThickness (
                    if body="crank" then "6632.dat" else "32316.dat")) |> List.min
                let high = members |> List.map (fun body -> depths[body]+Catalog.socketHalfThickness (
                    if body="crank" then "6632.dat" else "32316.dat")) |> List.max
                let part = if high-low<=40.0+1e-6 then "3673.dat" else "32556.dat"
                if high-low>60.0+1e-6 then invalidOp "Jansen pivot exceeds its stock pin span."
                let pivot = Motion.position source.Graph frame selected.Head.A |> Result.defaultWith invalidOp
                connections.Add {
                    Group=name group;Hinges=ids |> List.map name
                    Placement={Id=$"pivot-{name group}";Part=part;Color=8
                               Position=at ((low+high)/2.0) pivot
                               Rotation={X=Vec3.create 0 0 sign;Y=Vec3.create 0 1 0;Z=Vec3.create -sign 0 0}}}
            outputs.Add (Motion.foot prefix (name "foot-triangle") "toe" 4)
        bodies.Add (Motion.ground ground.Id (List.ofSeq groundSites))
        let program = {platform with Bodies=List.ofSeq bodies;Hinges=List.ofSeq hinges;Feet=List.ofSeq outputs}
        let genome = {stock with MechanismId=Realization.mechanismId program;Bodies=List.ofSeq choices
                                 Connections=List.ofSeq connections;Feet=List.ofSeq contacts}
        program,genome

    let sharedWalker feet =
        let program,genome = walker feet
        let instances = [
            for station in 0..1 do
              for side in 0..1 do
                let id = $"jansen-{station}-{side}"
                yield WalkerLegFamilies.instance id id (side=1) (float ((station+side)%2)*Math.PI) program]
        program,WalkerLegFamilies.bind "jansen-legs" instances program genome
