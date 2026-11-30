namespace LegoWalkers

open System
open System.Diagnostics
open System.IO
open System.Text.Json
open Xunit

module ConstructionSearchTests =
    let private goal id requires external =
        {Id=id;Kind="test";Subject=id;Requires=requires;External=external}
    let private choice id value dependencies parts bodies introduces =
        {Step={Goal=id;Rule="test-production";Choice=value;Dependencies=dependencies
               Parts=parts;Bodies=bodies;Cost=0.0;Introduced=[];Bonds=[]};Introduces=introduces}
    let private seed goals = ConstructionSearch.create "frozen-request-oracle" goals 64 16
    let private verdict exact =
        {Scope="frozen-request-oracle";EvidenceSha256="frozen-evidence";Reason="rigid-body-partition"
         Parts=["axle-part"];Bodies=["output"];Exact=exact
         Authority=if exact then "exact-witness" else "repair-advice"}
    let private expansion (proof: ConstructionProof) _ =
        let values = proof.Steps |> List.map (fun s -> s.Goal,s.Choice) |> Map.ofList
        if not(values.ContainsKey "frame") then
            Branch("frame",[choice "frame" "retained" [] ["frame-part"] ["chassis"] []])
        elif not(values.ContainsKey "axle") then
            Branch("axle",["long";"short"] |> List.map (fun value ->
                choice "axle" value ["frame"] ["axle-part"] ["output"] []))
        elif not(values.ContainsKey "brace") then
            Branch("brace",["near";"far"] |> List.map (fun value ->
                choice "brace" value ["frame"] ["brace-part"] ["chassis"] []))
        else Built(values["axle"]+"-"+values["brace"],proof)
    let private fixture () =
        seed [goal "frame" [] false;goal "axle" ["frame"] false
              goal "brace" ["frame"] false;goal "oracle" [] true]

    [<Fact>]
    let ``ranked candidates merge inherited alternatives before assigning production priority`` () =
        let domain = RankedCandidates.create snd [[("generated",2);("tied",2)];[("inherited",1);("generated",2)]]
        Assert.Equal<(string * int) list>(
            [("inherited",1);("generated",2);("tied",2)],RankedCandidates.toList domain)
        Assert.Equal<(int * string) list>(
            [0,"inherited";1,"generated";2,"tied"],RankedCandidates.mapi (fun index (name,_) -> index,name) domain)
        let empty = RankedCandidates.create id [[];[]] : RankedCandidates<int>
        Assert.Empty(RankedCandidates.toList empty)

    [<Fact>]
    let ``bounded candidates reserve diversity after merging and retain global production rank`` () =
        let ranked = RankedCandidates.createBy fst snd
                        [[("nominal",9);("generated",2);("other",3)]
                         [("inherited",1);("generated",0)]]
        let selected = ranked |> RankedCandidates.bound 3 [("nominal",9);("nominal",9)]
        Assert.Equal<(string * int) list>(
            [("inherited",1);("generated",2);("nominal",9)],BoundedCandidates.toList selected)
        Assert.Equal<(int * string) list>(
            [0,"inherited";1,"generated";2,"nominal"],
            selected |> BoundedCandidates.mapi (fun index (name,_) -> index,name))
        Assert.Equal(4,selected.AvailableCount)
        Assert.Equal(3,selected.Count)
        Assert.Equal(1,selected.ReservedCount)
        Assert.Equal(1,selected.OmittedCount)

    [<Fact>]
    let ``bounded candidates reject impossible reservations and describe an empty selection`` () =
        let ranked = RankedCandidates.create id [[1;2;3]]
        for limit,reserved in [-1,[];1,[1;2];2,[4]] do
            Assert.Throws<ArgumentException>(fun () -> RankedCandidates.bound limit reserved ranked |> ignore) |> ignore
        let empty = ranked |> RankedCandidates.bound 0 []
        Assert.Empty(BoundedCandidates.toList empty)
        Assert.Equal(3,empty.OmittedCount)
        let complete = ranked |> RankedCandidates.bound 5 [2]
        Assert.Equal<int list>([1;2;3],BoundedCandidates.toList complete)
        Assert.Equal(0,complete.OmittedCount)

    [<Fact>]
    let ``ranked prefixes stop without lookahead and preserve uncertainty through bounded merges`` () =
        let mutable examined,disposed = 0,false
        let source = seq {
            try
                for value in [4;4;1;3;2] do
                    examined<-examined+1
                    yield value
            finally disposed<-true
        }
        let prefix = RankedCandidates.prefix 2 id source
        Assert.Equal<int list>([1;4],RankedCandidates.toList prefix)
        Assert.Equal(3,examined)
        Assert.True disposed
        Assert.False prefix.EnumerationComplete
        let bounded = prefix |> RankedCandidates.bound 1 []
        Assert.Equal(1,bounded.OmittedCount)
        let merged = RankedCandidates.merge id
                         [RankedCandidates.ofBounded bounded;RankedCandidates.create id [[2]]]
                     |> RankedCandidates.filter ((<>) 1)
                     |> RankedCandidates.collect id (fun value -> [value;value+10])
                     |> RankedCandidates.bound 8 []
        Assert.Equal<int list>([2;12],BoundedCandidates.toList merged)
        Assert.False merged.EnumerationComplete
        Assert.False((RankedCandidates.prefix 0 id source).EnumerationComplete)
        Assert.Equal(3,examined)
        Assert.Throws<ArgumentException>(fun () -> RankedCandidates.prefix -1 id source |> ignore) |> ignore

    [<Fact>]
    let ``completed prefix enumeration does not erase subsequent selection truncation`` () =
        let complete = RankedCandidates.prefix 3 id [2;1]
        Assert.True complete.EnumerationComplete
        let selected = complete |> RankedCandidates.bound 1 []
        Assert.True selected.EnumerationComplete
        let downstream = RankedCandidates.ofBounded selected
        Assert.False downstream.EnumerationComplete

    [<Fact>]
    let ``blocked pool scheduling advice yields without pruning and survives checkpoint replay`` () =
        let state = seed [goal "layout" [] false;goal "support" ["layout"] false]
        let mutable alternateChecked = false
        let expand (proof: ConstructionProof) _ =
            let values = proof.Steps |> List.map (fun step -> step.Goal,step.Choice) |> Map.ofList
            if not(values.ContainsKey "layout") then
                Branch("layout",[choice "layout" "a-blocked-pool" [] [] [] [];choice "layout" "z-alternate" [] [] [] []])
            elif values["layout"]="z-alternate" then
                alternateChecked <- true
                Blocked {Gate="test";Outcome="reject";Code="alternate-tested";Diagnostics=[]}
            elif not(values.ContainsKey "support") then
                AdvisedBranch("support",[choice "support" "regenerated-witness" ["layout"] [] [] []],
                    {Bindings=["layout","a-blocked-pool"];Reason="bounded-motor-support-pool-blocked"})
            else
                Assert.True alternateChecked
                Built("retained-witness",proof)
        let result,witness = ConstructionSearch.next expand state
        Assert.True witness.IsSome
        Assert.Equal(0,result.Pruned)
        Assert.Single(result.Advisories) |> ignore
        let options = JsonSerializerOptions(PropertyNamingPolicy=JsonNamingPolicy.CamelCase)
        let restored = JsonSerializer.Deserialize<ConstructionSearchState>(JsonSerializer.Serialize(result,options),options)
        Assert.Equal<ConstructionAdvisory list>(result.Advisories,restored.Advisories)

    [<Fact>]
    let ``blocked advice preserves exact conflict without pruning other supports in the advised layout`` () =
        let state = seed [goal "layout" [] false;goal "support" ["layout"] false]
        let mutable alternateChecked = false
        let advice = {Bindings=["layout","a-blocked-pool"];Reason="bounded-motor-support-pool-blocked"}
        let bindings = advice.Bindings @ ["support","a-rejected"]
        let expand (proof: ConstructionProof) _ =
            let values = proof.Steps |> List.map (fun step -> step.Goal,step.Choice) |> Map.ofList
            if not(values.ContainsKey "layout") then
                Branch("layout",[choice "layout" "a-blocked-pool" [] [] [] [];choice "layout" "z-alternate" [] [] [] []])
            elif values["layout"]="z-alternate" then
                alternateChecked <- true
                Blocked {Gate="test";Outcome="reject";Code="alternate-tested";Diagnostics=[]}
            elif not(values.ContainsKey "support") then
                Branch("support",["a-rejected";"z-viable"] |> List.map (fun value ->
                    choice "support" value ["layout"] [] [] []))
            elif values["support"]="a-rejected" then
                BlockedByAdvised({Gate="test";Outcome="reject";Code="support-conflict";Diagnostics=[]},bindings,advice)
            else
                Assert.True alternateChecked
                Built("retained-layout-witness",proof)
        let result,witness = ConstructionSearch.next expand state
        Assert.True witness.IsSome
        Assert.Equal(0,result.Pruned)
        Assert.Equal<ConstructionAdvisory list>([advice],result.Advisories)
        Assert.Equal<(string * string) list>(bindings,(Assert.Single result.Nogoods).Bindings)
        Assert.True(result.Nogoods.Head.Feedback.Exact)

    [<Fact>]
    let ``productions discharge open obligations and record prerequisites`` () =
        let proof = (seed [goal "a" [] false;goal "b" ["a"] false]).Frontier.Head
        Assert.Throws<ArgumentException>(fun () ->
            ConstructionSearch.apply proof (choice "b" "x" [] [] [] []) |> ignore) |> ignore
        let first = ConstructionSearch.apply proof (choice "a" "x" [] ["part"] ["body"] [])
        Assert.Equal("b",(ConstructionSearch.openGoals first).Head.Id)
        Assert.Throws<ArgumentException>(fun () ->
            ConstructionSearch.apply first (choice "b" "x" ["a"] ["part"] ["body"] []) |> ignore) |> ignore
        let finished = ConstructionSearch.apply first (choice "b" "x" ["a"] [] [] [])
        Assert.Empty(ConstructionSearch.openGoals finished)

    [<Fact>]
    let ``cycles and duplicate obligation IDs are rejected`` () =
        Assert.Throws<ArgumentException>(fun () ->
            seed [goal "a" ["b"] false;goal "b" ["a"] false] |> ignore) |> ignore
        Assert.Throws<ArgumentException>(fun () ->
            seed [goal "a" [] false;goal "a" [] false] |> ignore) |> ignore

    [<Fact>]
    let ``incomplete local construction cannot become a witness or an acceptance`` () =
        let state = seed [goal "local" [] false;goal "oracle" [] true]
        Assert.Throws<ArgumentException>(fun () ->
            ConstructionSearch.next (fun _ _ -> Built("bad",())) state |> ignore) |> ignore
        Assert.Throws<ArgumentException>(fun () ->
            ConstructionSearch.accept "hash" {state with Pending=Some state.Frontier.Head} |> ignore) |> ignore

    [<Fact>]
    let ``exact feedback backtracks through part provenance without changing the scaffold`` () =
        let state,first = ConstructionSearch.next expansion (fixture ())
        let rejected = ConstructionSearch.reject (verdict true) state
        Assert.Equal<(string * string) list>(first.Value.Steps |> List.map (fun s -> s.Goal,s.Choice),rejected.Nogoods.Head.Bindings)
        Assert.Equal<string list>(["frame";"axle"],rejected.Nogoods.Head.Targets)
        let resumed,second = ConstructionSearch.next expansion rejected
        Assert.Equal(first.Value.Steps.Head,second.Value.Steps.Head)
        Assert.Equal("short",second.Value.Steps[1].Choice)
        Assert.Equal(2,resumed.SeenWitnesses.Length)
        Assert.True(ConstructionSearch.openGoals second.Value |> List.forall _.External)

    [<Fact>]
    let ``direct oracle contributors precede cheaper incidental dependencies`` () =
        let initial = seed [goal "frame" [] false;goal "aux" ["frame"] false
                            goal "axle" ["frame"] false;goal "bearing" ["aux";"axle"] false;goal "oracle" [] true]
        let expand (proof: ConstructionProof) _ =
            let values = proof.Steps |> List.map (fun s -> s.Goal,s.Choice) |> Map.ofList
            if not(values.ContainsKey "frame") then Branch("frame",[choice "frame" "same" [] [] ["chassis"] []])
            elif not(values.ContainsKey "aux") then
                Branch("aux",["a";"b"] |> List.map (fun v -> choice "aux" v ["frame"] ["aux-part"] ["other-shaft"] []))
            elif not(values.ContainsKey "axle") then
                Branch("axle",["a";"b"] |> List.map (fun v -> choice "axle" v ["frame"] ["axle-part"] ["output"] []))
            elif not(values.ContainsKey "bearing") then
                Branch("bearing",[choice "bearing" "same" ["aux";"axle"] ["bearing-part"] ["output"] []])
            else Built(values["aux"]+"-"+values["axle"],proof)
        let pending,original = ConstructionSearch.next expand initial
        let rejected = ConstructionSearch.reject (verdict true) pending
        Assert.Contains("aux",rejected.Nogoods.Head.Targets)
        Assert.DoesNotContain("aux",rejected.Nogoods.Head.Focus)
        let _,repaired = ConstructionSearch.next expand rejected
        Assert.Equal(original.Value.Steps[1],repaired.Value.Steps[1])
        Assert.NotEqual<string>(original.Value.Steps[2].Choice,repaired.Value.Steps[2].Choice)

    [<Fact>]
    let ``advisory hints are soft and feedback cannot cross oracle scopes`` () =
        let state,_ = ConstructionSearch.next expansion (fixture ())
        Assert.Throws<ArgumentException>(fun () ->
            ConstructionSearch.reject {(verdict true) with Scope="changed-library"} state |> ignore) |> ignore
        let soft = ConstructionSearch.reject (verdict false) state
        Assert.False(soft.Nogoods.Head.Feedback.Exact)
        let _,other = ConstructionSearch.next expansion soft
        Assert.True(other.IsSome)

    [<Fact>]
    let ``checkpoint feedback becomes separate repair advice and scoped pruning capabilities`` () =
        let pending,_ = ConstructionSearch.next expansion (fixture ())
        let soft = ConstructionSearch.reject (verdict false) pending |> ConstructionSearch.knowledge
        let hard = ConstructionSearch.reject (verdict true) pending |> ConstructionSearch.knowledge
        Assert.Single soft.RepairHints |> ignore
        Assert.Empty soft.Conflicts
        Assert.Single hard.RepairHints |> ignore
        let conflict = Assert.Single hard.Conflicts
        Assert.Equal(pending.Scope,conflict.Scope)
        Assert.Equal(ExactWitnessRejection,conflict.Kind)
        Assert.Equal<(string * string) list>(
            pending.Pending.Value.Steps |> List.map (fun step -> step.Goal,step.Choice),conflict.Bindings)
        Assert.Throws<ArgumentException>(fun () ->
            ConstructionSearch.conflictBindings "another-oracle" hard.Conflicts |> ignore) |> ignore

    [<Fact>]
    let ``checkpoint conflicts must be validated before expansion even when advice is soft`` () =
        let pending,_ = ConstructionSearch.next expansion (fixture ())
        for exact in [false;true] do
            let rejected = ConstructionSearch.reject (verdict exact) pending
            let original = rejected.Nogoods.Head
            let malformed =
                [{original with Feedback={original.Feedback with Scope="another-oracle"}}
                 {original with Feedback={original.Feedback with EvidenceSha256=""}}
                 {original with Feedback={original.Feedback with Authority=if exact then "finite-domain" else "exact-witness"}}
                 {original with Feedback={original.Feedback with Authority="unknown"}}
                 {original with Node=""}
                 {original with Bindings=[]}
                 {original with Bindings=["axle","long";"axle","short"]}
                 {original with Targets=["unrecorded-goal"]}
                 {original with Focus=["unrecorded-goal"]}]
            for nogood in malformed do
                let mutable expanded = false
                Assert.Throws<ArgumentException>(fun () ->
                    ConstructionSearch.next (fun _ _ -> expanded<-true;Built("unexpected",()))
                        {rejected with Nogoods=[nogood]} |> ignore) |> ignore
                Assert.False expanded

    [<Theory>]
    [<InlineData("let forged: ConstructionScopedConflict = { ConflictScope=\"scope\"; ConflictBindings=[\"goal\",\"choice\"] }", "FS1093")>]
    [<InlineData("let weaken (conflict: ConstructionScopedConflict) = { conflict with ConflictBindings=[] }", "FS1093")>]
    [<InlineData("let misuse (solver: Z3ConstructionSolver) (proof: ConstructionProof) (problem: ConstructionJointProblem) (advice: ConstructionAdvisory list) = solver.Plan(proof,advice,problem)", "FS0001")>]
    [<InlineData("let misuse (solver: Z3ConstructionSolver) (proof: ConstructionProof) (problem: ConstructionJointProblem) (hints: ConstructionRepairHint list) = solver.Plan(proof,hints,problem)", "FS0001")>]
    [<InlineData("let misuse (solver: Z3ConstructionSolver) (proof: ConstructionProof) (problem: ConstructionJointProblem) (facts: ConstructionFiniteRejection list) = solver.Plan(proof,facts,problem)", "FS0001")>]
    [<InlineData("let misuse (state: ConstructionSearchState) = ConstructionSearch.acceptChecked \"evidence\" state", "FS0001")>]
    [<InlineData("let forge (evidence: ConstructionVerifiedObligations) = { evidence with VerifiedGoals=[] }", "FS1093")>]
    [<InlineData("let forged: WalkerPackagingConstruction = { WitnessScreened=Unchecked.defaultof<_>; WitnessRealized=Unchecked.defaultof<_>; WitnessAddedPartIds=[]; WitnessRetainedFramePartIds=[]; WitnessRemovedPartIds=[]; WitnessDerivation=[]; WitnessClearance=Unchecked.defaultof<_> }", "FS1093")>]
    [<InlineData("let replace (witness: WalkerPackagingConstruction) (realized: RealizedWalker) = { witness with WitnessRealized=realized }", "FS1093")>]
    [<InlineData("let append (domain: BoundedCandidates<int>) = { domain with SelectedCandidates=[] }", "FS1093")>]
    [<InlineData("let append (domain: RankedCandidates<int>) = { domain with OrderedCandidates=[] }", "FS1093")>]
    [<InlineData("let unranked = RankedCandidates.bound 2 [] [3;1;2]", "FS0001")>]
    [<InlineData("let unbounded (domain: RankedCandidates<int>) = BoundedCandidates.mapi (fun index value -> index,value) domain", "FS0001")>]
    [<InlineData("let misuse (model: WalkerBalanceModel) = { model with TotalMassKg=model.SupportHalfSpanLdu.X }", "FS0001")>]
    [<InlineData("let misuse (component: WalkerComponentMass) = { component with MassKg=1.0<Microsoft.FSharp.Data.UnitSystems.SI.UnitSymbols.s> }", "FS0001")>]
    [<InlineData("let misuse (component: WalkerComponentMass) = Vec3.scale component.MassKg component.CenterLdu", "FS0001")>]
    let ``compiler protects construction contracts`` source diagnostic =
        let root = Path.GetFullPath(Path.Combine(__SOURCE_DIRECTORY__,"../.."))
        let start = ProcessStartInfo(Path.Combine(root,".tools/dotnet/dotnet"))
        start.WorkingDirectory <- root
        start.ArgumentList.Add "fsi"
        start.ArgumentList.Add "--nologo"
        start.ArgumentList.Add "--readline-"
        start.RedirectStandardInput <- true
        start.RedirectStandardOutput <- true
        start.RedirectStandardError <- true
        start.UseShellExecute <- false
        use compiler = Process.Start start
        let output = compiler.StandardOutput.ReadToEndAsync()
        let errors = compiler.StandardError.ReadToEndAsync()
        compiler.StandardInput.WriteLine($"#r @\"{typeof<ConstructionSearchState>.Assembly.Location}\";;")
        compiler.StandardInput.WriteLine("open LegoWalkers;;")
        compiler.StandardInput.WriteLine(source+";;")
        compiler.StandardInput.Close()
        if not(compiler.WaitForExit 30000) then
            compiler.Kill true
            failwith "Compiler rejection check timed out."
        let diagnostics = output.GetAwaiter().GetResult()+errors.GetAwaiter().GetResult()
        Assert.NotEqual(0,compiler.ExitCode)
        Assert.Contains(diagnostic,diagnostics)

    [<Fact>]
    let ``finite conflict reduction checks jointly freed choices and respects its budget`` () =
        let bindings = ["layout","blocked";"a","0";"b","0"]
        let domains = ["a",["0";"1"];"b",["0";"1"]]
        let mutable checkedAssignments = []
        let rejects assignment =
            checkedAssignments <- assignment::checkedAssignments
            let values = Map.ofList assignment
            Some(not(values["a"]="1" && values["b"]="1"))
        let reduced,checks = ConstructionSearch.minimizeFiniteConflict 8 bindings domains rejects
        Assert.Equal<(string * string) list>(["layout","blocked";"b","0"],reduced)
        Assert.Equal(6,checks)
        Assert.Contains(checkedAssignments,fun values -> Map.ofList values |> fun map -> map["a"]="1" && map["b"]="1")
        let bounded,count = ConstructionSearch.minimizeFiniteConflict 1 bindings domains (fun _ -> failwith "Budget exceeded")
        Assert.Equal<(string * string) list>(bindings,bounded)
        Assert.Equal(0,count)
        let mutable calls = 0
        let incomplete,_ = ConstructionSearch.minimizeFiniteConflict 8 bindings domains (fun _ ->
            calls<-calls+1
            if calls=1 then Some true else None)
        Assert.Equal<(string * string) list>(bindings,incomplete)
        Assert.Equal(2,calls)

    [<Fact>]
    let ``covered conflicts generalize only jointly exhausted finite domains`` () =
        let bindings = ["layout","blocked";"a","0";"b","0"]
        let domains = ["a",["0";"1"];"b",["0";"1"]]
        let clauses =
            [for a,b in ["0","0";"0","1";"1","0"] do
                 yield ["layout","blocked";"a",a;"b",b]]
        let partial,_ = ConstructionSearch.minimizeCoveredConflict 32 bindings domains clauses
        Assert.Equal<(string * string) list>(["layout","blocked";"b","0"],partial)
        let complete,_ = ConstructionSearch.minimizeCoveredConflict 32 bindings domains
                            (["layout","blocked";"a","1";"b","1"]::clauses)
        Assert.Equal<(string * string) list>(["layout","blocked"],complete)
        let unrelated = clauses |> List.map (fun clause ->
            clause |> List.map (fun (goal,value) -> goal,if goal="layout" then "other" else value))
        let unchanged,_ = ConstructionSearch.minimizeCoveredConflict 32 bindings domains unrelated
        Assert.Equal<(string * string) list>(bindings,unchanged)

    [<Fact>]
    let ``family slices reach other layouts and preserve deferred branches across checkpoints`` () =
        let goals = [{goal "layout" [] false with Kind="layout"}
                     goal "axle" ["layout"] false;goal "oracle" [] true]
        let initial = ConstructionSearch.create "fair-scope" goals 4 1
                      |> ConstructionSearch.withFamilyScheduling ["layout"] 4
        let mutable layouts = []
        let expand (proof: ConstructionProof) _ =
            let values = proof.Steps |> List.map (fun step -> step.Goal,step.Choice) |> Map.ofList
            if not(values.ContainsKey "layout") then
                Branch("layout",["a";"b";"c"] |> List.map (fun value -> choice "layout" value [] [] [] []))
            elif not(values.ContainsKey "axle") then
                layouts <- layouts @ [values["layout"]]
                let count = if values["layout"]="c" then 1 else 40
                Branch("axle",[for index in 1..count do yield choice "axle" (string index) ["layout"] [] [] []])
            elif values["layout"]="c" then Built("clear",proof)
            else Blocked {Gate="support";Outcome="reject";Code="blocked";Diagnostics=[]}
        let limited,witness = ConstructionSearch.next expand initial
        Assert.True(witness.IsNone)
        Assert.Equal(0,limited.Discarded)
        Assert.InRange(limited.Frontier.Length,0,1)
        Assert.NotEmpty(limited.Deferred)
        let options = JsonSerializerOptions(PropertyNamingPolicy=JsonNamingPolicy.CamelCase)
        let checkpoint = JsonSerializer.Deserialize<ConstructionSearchState>(Realization.json limited,options)
        Assert.Equal(limited,checkpoint)
        let resumed,built = ConstructionSearch.next expand {checkpoint with MaximumStates=64}
        Assert.True(built.IsSome)
        Assert.Equal<string list>(["a";"b";"c"],layouts)
        Assert.InRange(resumed.Visited,1,20)
        Assert.NotEmpty(resumed.Deferred)

    [<Fact>]
    let ``active frontier window never drops a late viable production`` () =
        let initial = ConstructionSearch.create "deferred-scope" [goal "a" [] false;goal "oracle" [] true] 64 2
        let expand (proof: ConstructionProof) _ =
            if proof.Steps.IsEmpty then
                Branch("a",[for index in 0..19 do
                                yield {choice "a" (string index) [] [] [] [] with
                                           Step={ (choice "a" (string index) [] [] [] []).Step with Cost=float index}}])
            elif proof.Steps.Head.Choice="19" then Built("late",proof)
            else Blocked {Gate="support";Outcome="reject";Code="blocked";Diagnostics=[]}
        let state,witness = ConstructionSearch.next expand initial
        Assert.True(witness.IsSome)
        Assert.Equal("19",witness.Value.Steps.Head.Choice)
        Assert.Equal(21,state.Visited)
        Assert.Equal(0,state.Discarded)

    [<Fact>]
    let ``inconclusive constraint checks remain explicit and do not reject a viable proof`` () =
        let initial = seed [goal "frame" [] false;goal "oracle" [] true]
        let check _ _ = Inconclusive "symbolic-check-budget-exhausted"
        let expand (proof: ConstructionProof) _ =
            if proof.Steps.IsEmpty then Branch("frame",[choice "frame" "same" [] [] [] []])
            else Built("witness",proof)
        let state,witness = ConstructionSearch.nextObservedWithConstraints (Some check) (fun _ _ _ -> ()) expand initial
        Assert.True(witness.IsSome)
        Assert.Equal(0,state.ConstraintPruned)
        Assert.Equal<string list>(["symbolic-check-budget-exhausted"],state.ConstraintWarnings)
        Assert.Equal(2,state.ConstraintChecks)
        Assert.Equal("frame",state.Domains.Head.Goal)

    [<Fact>]
    let ``constraint explanations prune before expansion and must match proof assumptions`` () =
        let initial = seed [goal "frame" [] false;goal "oracle" [] true]
        let mutable expanded = []
        let expand (proof: ConstructionProof) _ =
            if proof.Steps.IsEmpty then
                Branch("frame",["blocked";"clear"] |> List.map (fun value -> choice "frame" value [] [] [] []))
            else
                expanded <- expanded @ [proof.Steps.Head.Choice]
                Built("witness",proof)
        let check _ (proof: ConstructionProof) =
            if proof.Steps |> List.exists (fun step -> step.Choice="blocked") then Inconsistent ["frame","blocked"]
            else Consistent
        let mutable observed = []
        let observe _ _ outcome =
            match outcome with
            | Some(FiniteDomainBlocked(gate,bindings)) -> observed <- (gate.Code,bindings)::observed
            | Some(Blocked _) | Some(BlockedBy _) -> failwith "Finite solver rejection was promoted to a local predicate."
            | _ -> ()
        let state,witness = ConstructionSearch.nextObservedWithConstraints (Some check) observe expand initial
        Assert.True(witness.IsSome)
        Assert.Equal<string list>(["clear"],expanded)
        Assert.Equal(1,state.ConstraintPruned)
        Assert.Equal<string * (string * string) list>(("bounded-domain-inconsistent",["frame","blocked"]),Assert.Single observed)
        Assert.Empty state.Nogoods
        let invalidCheck _ _ = Inconsistent ["frame","not-an-assumption"]
        Assert.Throws<ArgumentException>(fun () ->
            ConstructionSearch.nextObservedWithConstraints (Some invalidCheck) (fun _ _ _ -> ()) expand initial |> ignore) |> ignore

    [<Fact>]
    let ``compatible joint guidance gives a progressing family time to finish verification`` () =
        let goals = goal "layout" [] false :: [for n in 1..5 -> goal $"support-{n}" ["layout"] false]
        let initial = seed goals |> ConstructionSearch.withFamilyScheduling ["test"] 2
        let expand (proof: ConstructionProof) _ =
            match proof.Steps with
            | [] -> Branch("layout",[choice "layout" "a-planned" [] [] [] [];choice "layout" "z-alternate" [] [] [] []])
            | layout::_ when layout.Choice="z-alternate" ->
                failwith "A compatible progressing plan was interrupted before its local verification."
            | _ ->
                match ConstructionSearch.openGoals proof with
                | next::_ ->
                    let selected = choice next.Id "compatible" ["layout"] [] [] []
                    GuidedBranch(next.Id,[selected],"compatible")
                | [] -> Built("verified-plan",proof)
        let state,witness = ConstructionSearch.next expand initial
        Assert.True witness.IsSome
        Assert.Equal(7,state.Visited)
        Assert.Equal(0,state.Pruned)

    [<Fact>]
    let ``joint guidance selects a preferred branch without changing immutable production cost`` () =
        let initial = seed [goal "frame" [] false;goal "oracle" [] true]
        let cheap = choice "frame" "cheap" [] [] [] []
        let planned = {choice "frame" "planned" [] [] [] [] with
                           Step={ (choice "frame" "planned" [] [] [] []).Step with Cost=10.0}}
        let expand (proof: ConstructionProof) _ =
            if proof.Steps.IsEmpty then GuidedBranch("frame",[cheap;planned],"planned")
            elif proof.Steps.Head=planned.Step then Built("planned",proof)
            else Blocked {Gate="support";Outcome="reject";Code="unplanned";Diagnostics=[]}
        let state,witness = ConstructionSearch.next expand initial
        Assert.True(witness.IsSome)
        Assert.Equal(2,state.Visited)
        Assert.Equal(planned.Step,witness.Value.Steps.Head)
        Assert.Equal<string list>(["cheap";"planned"],state.Domains.Head.Choices)

    [<Fact>]
    let ``local causal conflict skips unrelated siblings and survives checkpoint continuation`` () =
        let initial = seed [goal "layout" [] false;goal "easy" ["layout"] false
                            goal "socket" ["layout"] false;goal "oracle" [] true]
        let mutable conflicts = 0
        let expand (proof: ConstructionProof) _ =
            let values = proof.Steps |> List.map (fun s -> s.Goal,s.Choice) |> Map.ofList
            if not(values.ContainsKey "layout") then
                Branch("layout",["blocked";"clear"] |> List.map (fun v -> choice "layout" v [] [] [] []))
            elif not(values.ContainsKey "easy") then
                Branch("easy",["a";"b";"c";"d"] |> List.map (fun v -> choice "easy" v ["layout"] [] [] []))
            elif values["layout"]="blocked" then
                conflicts<-conflicts+1
                BlockedBy({Gate="support";Outcome="reject";Code="bounded-domain-empty";Diagnostics=["socket"]},
                          ["layout","blocked"])
            elif not(values.ContainsKey "socket") then
                Branch("socket",[choice "socket" "route" ["layout"] [] [] []])
            else Built("witness",proof)
        let state,witness = ConstructionSearch.next expand initial
        Assert.True(witness.IsSome)
        Assert.Equal(1,conflicts)
        Assert.Equal("clear",witness.Value.Steps.Head.Choice)
        Assert.Equal(3,state.Pruned)
        Assert.Equal<(string * string) list>(["layout","blocked"],state.Nogoods.Head.Bindings)
        Assert.Equal(LocalPredicateRejection,(ConstructionSearch.knowledge state).Conflicts.Head.Kind)
        let options = JsonSerializerOptions(PropertyNamingPolicy=JsonNamingPolicy.CamelCase)
        let checkpoint = JsonSerializer.Deserialize<ConstructionSearchState>(Realization.json state,options)
        Assert.Equal<ConstructionNogood list>(state.Nogoods,checkpoint.Nogoods)
        Assert.Throws<ArgumentException>(fun () ->
            ConstructionSearch.next (fun _ _ ->
                BlockedBy({Gate="support";Outcome="reject";Code="bad";Diagnostics=[]},["layout","unknown"])) initial
            |> ignore) |> ignore

    [<Theory>]
    [<InlineData(false)>]
    [<InlineData(true)>]
    let ``finite pool rejection cannot become a hard clause excluding an unseen sibling`` advised =
        let initial = seed [goal "layout" [] false;goal "support" ["layout"] false;goal "oracle" [] true]
        let mutable rejectedNode = ""
        let expand (proof: ConstructionProof) _ =
            let values = proof.Steps |> List.map (fun step -> step.Goal,step.Choice) |> Map.ofList
            if not(values.ContainsKey "layout") then
                Branch("layout",[choice "layout" "same" [] [] [] []])
            elif not(values.ContainsKey "support") then
                Branch("support",["a-bounded";"b-unseen"] |> List.map (fun value ->
                    choice "support" value ["layout"] [] [] []))
            elif values["support"]="a-bounded" then
                rejectedNode <- ConstructionSearch.nodeId proof
                let gate = {Gate="support";Outcome="reject";Code="bounded-pool-empty";Diagnostics=[]}
                if advised then
                    FiniteDomainBlockedAdvised(gate,["layout","same"],{Bindings=["layout","same"];Reason="yield-pool"})
                else FiniteDomainBlocked(gate,["layout","same"])
            else Built("unseen-sibling",proof)
        let state,witness = ConstructionSearch.next expand initial
        Assert.True witness.IsSome
        Assert.Equal("b-unseen",witness.Value.Steps[1].Choice)
        Assert.Equal(0,state.Pruned)
        let options = JsonSerializerOptions(PropertyNamingPolicy=JsonNamingPolicy.CamelCase)
        let restored = JsonSerializer.Deserialize<ConstructionSearchState>(Realization.json state,options)
        let facts = ConstructionSearch.knowledge restored
        Assert.Empty facts.Conflicts
        Assert.Single facts.RepairHints |> ignore
        let finite = Assert.Single facts.BoundedRejections
        Assert.Equal(initial.Scope,finite.Scope)
        Assert.Equal(rejectedNode,finite.Node)
        Assert.Equal<(string * string) list>(["layout","same"],finite.Bindings)
        Assert.False(restored.Nogoods.Head.Feedback.Exact)
        Assert.Equal((if advised then 1 else 0),restored.Advisories.Length)

    [<Fact>]
    let ``checked external obligations remain bound to the complete pending proof`` () =
        let pending,_ = ConstructionSearch.next expansion (fixture ())
        let verified = ConstructionSearch.verifyExternal "exact-evidence" ["oracle"] pending
        let proof = pending.Pending.Value
        let changed = {proof with Steps={proof.Steps.Head with Cost=1.0}::proof.Steps.Tail}
        Assert.Equal(ConstructionSearch.nodeId proof,ConstructionSearch.nodeId changed)
        Assert.Throws<ArgumentException>(fun () ->
            ConstructionSearch.acceptChecked verified {pending with Pending=Some changed} |> ignore) |> ignore
        Assert.Throws<ArgumentException>(fun () ->
            ConstructionSearch.acceptChecked verified {pending with Scope="another-scope"} |> ignore) |> ignore
        Assert.Throws<ArgumentException>(fun () ->
            ConstructionSearch.acceptChecked verified {pending with Pending=None} |> ignore) |> ignore
        let accepted,certified = ConstructionSearch.acceptChecked verified pending
        Assert.Equal("oracle-accepted",accepted.Status)
        Assert.Empty(ConstructionSearch.openGoals certified)
        Assert.Equal("exact-evidence",(List.last certified.Steps).Choice)

    [<Fact>]
    let ``checkpoint roundtrip reproduces continuation and bound accounting`` () =
        let pending,_ = ConstructionSearch.next expansion (fixture ())
        let state = ConstructionSearch.reject (verdict true) pending
        let options = JsonSerializerOptions(PropertyNamingPolicy=JsonNamingPolicy.CamelCase)
        let restored = JsonSerializer.Deserialize<ConstructionSearchState>(Realization.json state,options)
        let expected,witness = ConstructionSearch.next expansion state
        let actual,replayed = ConstructionSearch.next expansion restored
        Assert.Equal(expected,actual)
        Assert.Equal(witness,replayed)
        let bound = ConstructionSearch.create "scope" [goal "a" [] false] 1 1
        let limited,_ = ConstructionSearch.next (fun _ _ ->
            Branch("a",[choice "a" "one" [] [] [] [];choice "a" "two" [] [] [] []])) bound
        Assert.Equal("state-bound-reached",limited.Status)
        Assert.Equal(1,limited.Visited)
        Assert.Equal(0,limited.Discarded)
        Assert.Single(limited.Deferred) |> ignore

    [<Fact>]
    let ``observing search exposes live partial terms without changing decisions or accounting`` () =
        let events = ResizeArray<_>()
        let observe (state: ConstructionSearchState) proof (outcome: ConstructionExpansion<ConstructionProof> option) =
            events.Add(state.Visited,proof,outcome.IsSome)
        let expected,witness = ConstructionSearch.next expansion (fixture ())
        let actual,observed = ConstructionSearch.nextObserved observe expansion (fixture ())
        Assert.Equal(expected,actual)
        Assert.Equal(witness,observed)
        Assert.True(events |> Seq.exists (fun (_,proof,finished) -> not finished && not((ConstructionSearch.openGoals proof).IsEmpty)))
        Assert.Equal(expected.Visited*2,events.Count)

    [<Fact>]
    let ``oracle acceptance closes external goals only after local witnesses`` () =
        let pending,proof = ConstructionSearch.next expansion (fixture ())
        Assert.Equal("oracle",(ConstructionSearch.openGoals proof.Value).Head.Id)
        let state,accepted = ConstructionSearch.accept "immutable-oracle-report" pending
        Assert.Equal("oracle-accepted",state.Status)
        Assert.Empty(ConstructionSearch.openGoals accepted)
        Assert.Equal("external-oracle",accepted.Steps |> List.last |> _.Rule)

    [<Fact>]
    let ``explicit external connectivity cannot be certified by a generic acceptance`` () =
        let local = goal "frame" [] false
        let connectivity = {goal "library-connectivity" ["frame"] true with Kind="exact-rigid-connectivity"}
        let proof = (seed [local;connectivity;goal "oracle" ["library-connectivity"] true]).Frontier.Head
                    |> fun proof -> ConstructionSearch.apply proof (choice "frame" "fixed" [] ["beam"] ["chassis"] [])
        let state = {seed proof.Goals with Pending=Some proof}
        Assert.Throws<ArgumentException>(fun () -> ConstructionSearch.accept "report" state |> ignore) |> ignore
        Assert.Throws<ArgumentException>(fun () -> ConstructionSearch.acceptVerified "report" ["oracle"] state |> ignore) |> ignore
        let _,accepted = ConstructionSearch.acceptVerified "report" ["oracle";"library-connectivity"] state
        Assert.Empty(ConstructionSearch.openGoals accepted)
        Assert.Equal("library-connectivity",accepted.Steps[1].Goal)

    [<Theory>]
    [<InlineData("rigid-bond-engagement")>]
    [<InlineData("joint-port-engagement")>]
    let ``precise engagement feedback does not focus every chassis production`` reason =
        let state,_ = ConstructionSearch.next expansion (fixture ())
        let rejected = ConstructionSearch.reject {(verdict true) with Reason=reason;Parts=["brace-part"];Bodies=["chassis"]} state
        Assert.Equal<string list>(["brace"],rejected.Nogoods.Head.Focus)

    [<Fact>]
    let ``partition feedback retains affected shaft productions even when displaced members have other producers`` () =
        let state,_ = ConstructionSearch.next expansion (fixture ())
        let rejected = ConstructionSearch.reject {(verdict true) with Parts=["brace-part"];Bodies=["output"]} state
        Assert.Contains("brace",rejected.Nogoods.Head.Focus)
        Assert.Contains("axle",rejected.Nogoods.Head.Focus)

    [<Fact>]
    let ``joint preservation alone requires explicit oracle certification`` () =
        let frame = goal "frame" [] false
        let preservation = {goal "preserve-pivot" ["frame"] true with Kind="exact-joint-preservation"}
        let proof = (seed [frame;preservation;goal "oracle" [] true]).Frontier.Head
                    |> fun proof -> ConstructionSearch.apply proof (choice "frame" "fixed" [] ["beam"] ["chassis"] [])
        let state = {seed proof.Goals with Pending=Some proof}
        Assert.Throws<ArgumentException>(fun () -> ConstructionSearch.accept "report" state |> ignore) |> ignore
        Assert.Throws<ArgumentException>(fun () -> ConstructionSearch.acceptVerified "report" ["oracle"] state |> ignore) |> ignore
        let _,accepted = ConstructionSearch.acceptVerified "report" ["oracle";"preserve-pivot"] state
        Assert.Empty(ConstructionSearch.openGoals accepted)

    [<Fact>]
    let ``rigid bonds must record their physical producer dependencies`` () =
        let proof = (seed [goal "parts" [] false;goal "bond" ["parts"] false]).Frontier.Head
        let proof = ConstructionSearch.apply proof (choice "parts" "fixed" [] ["a";"b";"pin"] ["chassis"] [])
        let bond = {Connector="pin";PartA="a";PositionA=Vec3.zero;AxisA=Vec3.create 0 0 1
                    PartB="b";PositionB=Vec3.create 0 0 20;AxisB=Vec3.create 0 0 1}
        let selected = choice "bond" "fixed" ["parts"] [] ["chassis"] []
        let selected = {selected with Step={selected.Step with Bonds=[bond]}}
        ConstructionSearch.apply proof selected |> ignore
        Assert.Throws<ArgumentException>(fun () ->
            ConstructionSearch.apply proof {selected with Step={selected.Step with Dependencies=[]}} |> ignore) |> ignore

    [<Fact>]
    let ``dependency refresh retains only previously introduced obligations`` () =
        let original = seed [goal "root" [] false;goal "oracle" [] true]
        let expand (proof: ConstructionProof) _ =
            if proof.Steps.IsEmpty then
                Branch("root",["a";"b"] |> List.map (fun value ->
                    choice "root" value [] ["axle-part"] ["output"] [goal "child" ["root"] false]))
            elif proof.Steps.Length=1 then
                Branch("child",[choice "child" "fixed" ["root"] [] [] []])
            else Built(proof.Steps.Head.Choice,())
        let pending,_ = ConstructionSearch.next expand original
        let resumed,witness = pending |> ConstructionSearch.reject (verdict true) |> ConstructionSearch.next expand
        Assert.True(witness.IsSome)
        Assert.Equal(3,resumed.Pending.Value.Goals.Length)
