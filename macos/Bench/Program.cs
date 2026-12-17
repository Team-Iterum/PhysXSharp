// Sector benchmark of libPhysXSharpNative through the game server's own Iterum.PhysX package.
// Builds scenes the way x-btf-server does: kinematic triangle-mesh stations (slowly rotating, pose pushed as a
// kinematic target) and asteroids, dynamic convex hulls (gravity off, damping 100, random filter word, pose pushed
// every other step), CCD missiles flying on their velocity, kinematic "trigger" bodies (word0 = 1: sphere mines and
// a triangle-mesh dock trigger), a CCD scene. Contacts are collected in the callback, like MapInstance.Contacts.
//
//   dotnet Bench.dll [meshDir]   env: SCENARIO=quiet|sector7|battle|churn  STEPS=3000  WARMUP=300  THREADS=1  SEED=1
//                                PHYSX_WORKERS=0 (initPhysics numThreads, as the server's --physics-threads)
//
// THREADS > 1 steps that many independent sectors on their own threads at once, like the server's map threads.
// churn: sector7, and each step also makes what the server makes at run time on a map thread (a sphere geometry like
// a mine's, an AI's overlap and raycast buffers, a short-lived body) and queries with them: with THREADS > 1 it
// tests the native registries under concurrent writers and readers.
using System.Diagnostics;
using System.Globalization;
using Iterum.Physics;
using Iterum.Physics.PhysXImpl;
using Iterum.Things;
using Iterum.ThingTypes;
using UnityEngine;

var meshDir = args.Length > 0 ? args[0] : Path.Combine(Environment.GetEnvironmentVariable("HOME")!,
    "LocalProjects/x-btf-server/X-BTF-Descriptions/ThingData/Mesh");
string scenario = Env("SCENARIO", "sector7");
int steps = int.Parse(Env("STEPS", "3000")), warmup = int.Parse(Env("WARMUP", "300"));
int threads = int.Parse(Env("THREADS", "1")), seed = int.Parse(Env("SEED", "1"));

var physics = new Physics { LogDebug = e => Console.WriteLine($"[PhysX] {e}") };
PhysicsAlias.GlobalPhysics = physics;
// As the game server's GameServerApp.InitPhysics: Physics.Init has no thread count (it asks for one worker per core),
// so the API comes up the same way with PHYSX_WORKERS (default 0, the server's --physics-threads default).
{
    var api = new AdvancedDLSupport.NativeLibraryBuilder(AdvancedDLSupport.ImplementationOptions.UseIndirectCalls |
                                                         AdvancedDLSupport.ImplementationOptions.EnableOptimizations)
        .ActivateInterface<IPhysicsAPI>("PhysXSharpNative");
    api.initLog(physics.LogDebug, physics.LogError);
    api.initPhysics(false, int.Parse(Env("PHYSX_WORKERS", "0")), 0.5f, 5f, physics.LogCritical);
    var flags = System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic;
    typeof(Physics).GetProperty(nameof(physics.API), flags)!.SetValue(physics, api);
    typeof(Physics).GetField("isCreated", flags)!.SetValue(physics, true);
}

var assets = new Assets(meshDir);
var cfg = scenario switch
{
    "quiet" => new Config(Stations: 1, Asteroids: 10, ShipsNear: 0, ShipsOpen: 0, Missiles: 0, Mines: 0, DockTriggers: 0),
    "sector7" => new Config(Stations: 8, Asteroids: 10, ShipsNear: 8, ShipsOpen: 10, Missiles: 0, Mines: 2, DockTriggers: 1),
    "battle" => new Config(Stations: 8, Asteroids: 10, ShipsNear: 30, ShipsOpen: 50, Missiles: 40, Mines: 6, DockTriggers: 4),
    "churn" => new Config(Stations: 8, Asteroids: 10, ShipsNear: 8, ShipsOpen: 10, Missiles: 0, Mines: 2, DockTriggers: 1, Churn: true),
    _ => throw new ArgumentException($"unknown SCENARIO {scenario}")
};

var sectors = Enumerable.Range(0, threads).Select(i => new Sector(assets, cfg, seed + i)).ToArray();
if (cfg.Churn) sectors[0].Churn();
var wall = Stopwatch.StartNew();
if (threads == 1) sectors[0].Run(warmup, steps);
else
{
    var workers = sectors.Select(s => new Thread(() => s.Run(warmup, steps)) { IsBackground = true }).ToArray();
    foreach (var w in workers) w.Start();
    foreach (var w in workers) w.Join();
}
wall.Stop();

var all = sectors.SelectMany(s => s.StepUs).OrderBy(v => v).ToArray();
double P(double q) => all[Math.Min(all.Length - 1, (int)(q * all.Length))];
Console.WriteLine($"scenario={scenario} threads={threads} steps={steps} bodies/sector={sectors[0].Bodies} " +
                  $"step mean {all.Average():F1} us  p50 {P(0.5):F1}  p99 {P(0.99):F1}  | pose push mean " +
                  $"{sectors.Average(s => s.PoseUs.Average()):F1} us ({sectors[0].PosePushes / (double)steps:F1} calls) | " +
                  $"contacts/step {sectors.Average(s => s.Contacts / (double)steps):F1}  triggers/step " +
                  $"{sectors.Average(s => s.Triggers / (double)steps):F2} | wall {wall.Elapsed.TotalSeconds:F2} s" +
                  (threads == 1 ? $" | digest {sectors[0].Digest:F6}" : "") +
                  (cfg.Churn ? $" | query hits {sectors.Sum(s => s.QueryHits)}" : ""));

static string Env(string name, string fallback) => Environment.GetEnvironmentVariable(name) is { Length: > 0 } v ? v : fallback;

record Config(int Stations, int Asteroids, int ShipsNear, int ShipsOpen, int Missiles, int Mines, int DockTriggers, bool Churn = false);

sealed class Assets
{
    public readonly (IGeometry geo, float radius)[] Stations, Asteroids, Ships;
    public readonly IGeometry Missile, Mine, DockTrigger;

    static readonly string[] StationNames =
    {
        "Argon Chip Plant", "Argon Shipyard", "Argon Trade Station", "Boron Solar Power Plant",
        "Argon Equipment Dock", "Boron Ore Mine", "Argon Solar Station", "Argon Computer Plant"
    };
    static readonly string[] AsteroidNames = { "Asteroid 0", "Asteroid 1", "Asteroid 2", "Asteroid 3", "Asteroid 4" };
    static readonly string[] ShipNames = { "Argon M3", "Boron M5", "Teladi M6", "Argon TS", "Pirate M4" };

    public Assets(string dir)
    {
        (IGeometry, float) Triangle(string n) =>
            (Physics.LoadTriangleMeshGeometry(Path.Combine(dir, n + "_Mesh.mesh")), Radius(Load(Path.Combine(dir, n + "_Mesh.txt"))));
        (IGeometry, float) Convex(string n)
        {
            var m = Load(Path.Combine(dir, n + "_Mesh.txt"));
            return (PhysicsAlias.GlobalPhysics.CreateConvexMeshGeometry(m), Radius(m));
        }
        Stations = StationNames.Select(Triangle).ToArray();
        Asteroids = AsteroidNames.Select(Triangle).ToArray();
        Ships = ShipNames.Select(Convex).ToArray();
        Missile = PhysicsAlias.GlobalPhysics.CreateSphereGeometry(0.03f);
        Mine = PhysicsAlias.GlobalPhysics.CreateSphereGeometry(2f);
        DockTrigger = Physics.LoadTriangleMeshGeometry(Path.Combine(dir, "Argon M1 Dock Trigger_Mesh.mesh"));
    }

    static float Radius(IModelData m) => m.Points.Max(p => p.magnitude);

    static IModelData Load(string path)
    {
        var pts = new List<Vector3>(); var tris = new List<int>();
        foreach (var line in File.ReadLines(path))
        {
            if (line.Length < 2 || line.StartsWith("//")) continue;
            if (line[0] == 'v') { var s = line[2..].Split('/'); pts.Add(new Vector3(F(s[0]), F(s[1]), F(s[2]))); }
            else if (line[0] == 'i') tris.Add(int.Parse(line[2..]));
        }
        return new Model { Points = pts.ToArray(), Triangles = tris.ToArray() };
        static float F(string s) => float.Parse(s.Replace(',', '.'), CultureInfo.InvariantCulture);
    }
}

sealed class Sector
{
    const float Dt = 0.02f; // the server steps its maps at 50 Hz
    readonly PhysicsWorld world;
    readonly System.Random rnd;
    readonly bool churn;
    public long QueryHits;
    readonly List<ContactReport> contacts = new();
    readonly List<(DynamicObject body, Vector3 centre, float radius, float angle)> stations = new();
    readonly List<Ship> ships = new();
    readonly List<(DynamicObject body, Vector3 start, Vector3 velocity)> missiles = new();
    public readonly List<double> StepUs = new(), PoseUs = new();
    public long Contacts, Triggers, PosePushes;
    public double Digest; // contact content, to compare two builds of the library
    public int Bodies;
    const float Extent = 400f;

    sealed class Ship
    {
        public DynamicObject Body;
        public Vector3 Centre, Axis, Velocity, Position;
        public float Radius, Angle, AngularSpeed;
        public bool Orbit, Flip;
    }

    public Sector(Assets a, Config c, int seed)
    {
        rnd = new System.Random(seed);
        churn = c.Churn;
        world = PhysicsWorldFactory.CreateWorld(Vector3.zero, ccd: Environment.GetEnvironmentVariable("CCD") != "0");
        world.Create();
        world.ContactReport += (_, e) => contacts.Add(e);

        var stationCentres = new List<(Vector3 p, float r)>();
        for (int i = 0; i < c.Stations; i++)
        {
            var (geo, r) = a.Stations[i % a.Stations.Length];
            var p = new Vector3((i % 4 - 1.5f) * 180f, 0, (i / 4 - 0.5f) * 180f);
            var body = (DynamicObject)world.CreateDynamic(new[] { geo }, p, Quaternion.identity, PhysicsObjectFlags.Kinematic, 0, 0);
            body.Thing = new Body("station");
            stations.Add((body, p, r, 0));
            stationCentres.Add((p, r));
        }
        for (int i = 0; i < c.Asteroids; i++)
        {
            var (geo, _) = a.Asteroids[i % a.Asteroids.Length];
            var body = world.CreateDynamic(new[] { geo }, RandomPoint(Extent, 60f), RandomRotation(), PhysicsObjectFlags.Kinematic, 0, 0);
            body.Thing = new Body("asteroid");
        }
        for (int i = 0; i < c.ShipsNear + c.ShipsOpen; i++)
        {
            var (geo, r) = a.Ships[i % a.Ships.Length];
            var s = new Ship { Radius = r, Flip = (i & 1) == 0 };
            if (i < c.ShipsNear)
            {
                // Circles a station just outside its bounding sphere: inside its bounds box, near the hull.
                var st = stationCentres[i % stationCentres.Count];
                s.Orbit = true;
                s.Centre = st.p;
                s.Radius = st.r * (0.75f + 0.3f * (float)rnd.NextDouble());
                s.Axis = Vector3.Normalize(new Vector3((float)rnd.NextDouble() - 0.5f, 1f, (float)rnd.NextDouble() - 0.5f));
                s.Angle = (float)(rnd.NextDouble() * Math.PI * 2);
                s.AngularSpeed = 0.15f / s.Radius; // ~0.15 units a step
            }
            else
            {
                s.Position = RandomPoint(Extent, 0);
                s.Velocity = Vector3.Normalize(RandomPoint(1, 0)) * (0.05f + 0.15f * (float)rnd.NextDouble());
            }
            s.Body = (DynamicObject)world.CreateDynamic(new[] { geo }, ShipPose(s), Quaternion.identity,
                PhysicsObjectFlags.DisableGravity, 10f, (uint)rnd.Next(1, int.MaxValue));
            s.Body.LinearDamping = 100f;
            s.Body.AngularDamping = 100f;
            s.Body.Thing = new Body("ship");
            ships.Add(s);
        }
        for (int i = 0; i < c.Missiles; i++)
        {
            var start = RandomPoint(Extent, 0);
            var v = Vector3.Normalize(RandomPoint(1, 0)) * 25f; // 0.5 units a step: CCD territory for small hulls
            var body = (DynamicObject)world.CreateDynamic(new[] { a.Missile }, start, Quaternion.identity,
                PhysicsObjectFlags.DisableGravity | PhysicsObjectFlags.CCD, 0.1f, (uint)rnd.Next(1, int.MaxValue));
            body.LinearVelocity = v;
            body.Thing = new Body("missile");
            missiles.Add((body, start, v));
        }
        // Trigger volumes, each with an open-space hull circling inside it (a ship in a mine's field, at a dock).
        var openShips = ships.Where(s => !s.Orbit).ToList();
        for (int i = 0; i < c.Mines + c.DockTriggers; i++)
        {
            bool mine = i < c.Mines;
            var p = RandomPoint(Extent * 0.5f, 0);
            var rotation = mine ? Quaternion.identity : RandomRotation();
            uint word = (uint)rnd.Next(1, int.MaxValue);
            if (Environment.GetEnvironmentVariable("TRIGGERS") != "0") // TRIGGERS=0: the hulls circle, no trigger bodies
            {
                var body = world.CreateDynamic(new[] { mine ? a.Mine : a.DockTrigger }, p, rotation,
                    PhysicsObjectFlags.Kinematic | PhysicsObjectFlags.Trigger, 0, word);
                body.Thing = new Body(mine ? "mine" : "dock trigger");
            }
            if (i >= openShips.Count) continue;
            var s = openShips[i];
            s.Orbit = true;
            s.Centre = p;
            s.Radius = mine ? 1.5f : 1f;
            s.Axis = Vector3.up;
            s.AngularSpeed = 0.02f;
        }
        Bodies = c.Stations + c.Asteroids + c.ShipsNear + c.ShipsOpen + c.Missiles + c.Mines + c.DockTriggers;
    }

    Vector3 RandomPoint(float extent, float minFromOrigin)
    {
        while (true)
        {
            var p = new Vector3((float)(rnd.NextDouble() * 2 - 1) * extent, (float)(rnd.NextDouble() * 2 - 1) * extent * 0.3f,
                (float)(rnd.NextDouble() * 2 - 1) * extent);
            if (p.magnitude >= minFromOrigin) return p;
        }
    }

    Quaternion RandomRotation() => Quaternion.Euler((float)rnd.NextDouble() * 360, (float)rnd.NextDouble() * 360, (float)rnd.NextDouble() * 360);

    static Vector3 ShipPose(Ship s)
    {
        if (!s.Orbit) return s.Position;
        var u = Vector3.Normalize(Vector3.Cross(s.Axis, Vector3.right));
        var w = Vector3.Cross(s.Axis, u);
        return s.Centre + (u * MathF.Cos(s.Angle) + w * MathF.Sin(s.Angle)) * s.Radius;
    }

    static readonly RaycastCallback RayCallback = (i, r, d, p, n) => { };
    long sceneRef => (long)sceneRefProperty.GetValue(sceneField.GetValue(world));
    static readonly System.Reflection.FieldInfo sceneField = typeof(PhysicsWorld).GetField("scene",
        System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance);
    static readonly System.Reflection.PropertyInfo sceneRefProperty = sceneField.FieldType.GetProperty("Ref");

    public void Churn()
    {
        var physics = PhysicsAlias.GlobalPhysics;
        var sphere = physics.CreateSphereGeometry(0.5f + (float)rnd.NextDouble());
        var overlap = physics.CreateOverlapBuffer<Body>(100);
        var ray = physics.CreateRaycastBuffer<Body>(10);
        var at = ships[rnd.Next(ships.Count)].Body.Transform.p;
        QueryHits += world.SphereCast(overlap, at, sphere);
        // The server's SafeRaycast: one process-wide callback. PhysicsWorld.Raycast hands the binding a new delegate per
        // call, which AdvancedDLSupport adds to a plain HashSet it keeps for good (a leak, and a race between threads).
        QueryHits += PhysicsAlias.API.sceneRaycast(sceneRef, ray.Ref, at + Vector3.up * 50f, Vector3.down, 100f, RayCallback);
        var body = world.CreateDynamic(new[] { sphere }, at + Vector3.right * 3f, Quaternion.identity,
            PhysicsObjectFlags.Kinematic, 0, (uint)rnd.Next(1, int.MaxValue));
        body.Thing = new Body("churn");
        body.Destroy();
    }

    public void Run(int warmup, int steps)
    {
        for (int i = 0; i < warmup; i++) Step(false);
        for (int i = 0; i < steps; i++) Step(true);
    }

    void Step(bool measure)
    {
        long t0 = Stopwatch.GetTimestamp();
        int pushes = 0;
        // Stations turn slowly: a changed kinematic target every step (PushedPose).
        for (int i = 0; i < stations.Count; i++)
        {
            var s = stations[i];
            s.angle += 0.0004f;
            stations[i] = s;
            s.body.SetKinematicTarget(s.centre, Quaternion.Euler(0, s.angle * Mathf.Rad2Deg, 0));
            pushes++;
        }
        // Hulls: the server moves them itself and pushes the pose every other step (Ship.Update).
        foreach (var s in ships)
        {
            if (s.Orbit) s.Angle += s.AngularSpeed;
            else
            {
                s.Position += s.Velocity;
                if (Mathf.Abs(s.Position.x) > Extent || Mathf.Abs(s.Position.z) > Extent) s.Velocity = -s.Velocity;
            }
            s.Flip = !s.Flip;
            if (!s.Flip) continue;
            s.Body.Transform = new APITrans(ShipPose(s), Quaternion.identity);
            pushes++;
        }
        for (int i = 0; i < missiles.Count; i++)
        {
            var m = missiles[i];
            var p = m.body.Transform.p;
            if (Mathf.Abs(p.x) > Extent || Mathf.Abs(p.z) > Extent)
            {
                m.body.Transform = new APITrans(m.start, Quaternion.identity);
                m.body.LinearVelocity = m.velocity;
                pushes++;
            }
        }
        if (churn) Churn();
        long t1 = Stopwatch.GetTimestamp();
        contacts.Clear();
        world.Step(Dt);
        long t2 = Stopwatch.GetTimestamp();
        if (!measure) return;
        foreach (var e in contacts)
        {
            if (e.isTrigger) { Triggers++; continue; }
            Contacts++;
            Digest += e.separation + e.position.x * 1e-3 + e.normal.y * 1e-2;
        }
        PosePushes += pushes;
        PoseUs.Add((t1 - t0) * 1e6 / Stopwatch.Frequency);
        StepUs.Add((t2 - t1) * 1e6 / Stopwatch.Frequency);
    }
}

class Body(string name) : IThing { public IThingType ThingType => null; public override string ToString() => name; }
class Model : IModelData { public int[] Triangles { get; set; } public Vector3[] Points { get; set; } }
