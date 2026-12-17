// PhysXSharp smoke test: the native wrapper built from source (PhysX 3.4) behind the server's own Iterum.PhysX
// package. Loads a real station collision mesh (cooked .mesh) and a ship convex hull from the server's ThingData,
// flies the hull into the station and prints the contact reports the server's BumpSolver gets. Without that data
// (CI, or SYNTHETIC=1) it cooks a box station and box hulls of the same sizes instead.
using System.Globalization;
using System.Runtime.InteropServices;
using Iterum.Physics;
using Iterum.Physics.PhysXImpl;
using Iterum.Things;
using Iterum.ThingTypes;
using UnityEngine;

var meshDir = args.Length > 0 ? args[0] : Path.Combine(Environment.GetEnvironmentVariable("HOME")!,
    "LocalProjects/x-btf-server/X-BTF-Descriptions/ThingData/Mesh");
string station = args.Length > 1 ? args[1] : "Argon Chip Plant_Mesh";
string ship = args.Length > 2 ? args[2] : "Argon M3_Mesh";
bool synthetic = Environment.GetEnvironmentVariable("SYNTHETIC") == "1" || (args.Length == 0 && !Directory.Exists(meshDir));
if (synthetic) (station, ship) = ("synthetic box station", "synthetic box hull");

PhysicsAlias.GlobalPhysics = new Physics { LogDebug = e => Console.WriteLine($"[PhysX] {e}") };
PhysicsAlias.GlobalPhysics.Init(isCreatePvd: false, toleranceLength: 0.5f, toleranceSpeed: 5f);

var world = PhysicsWorldFactory.CreateWorld(Vector3.zero, ccd: true);
world.Create();
var contacts = new List<ContactReport>();
world.ContactReport += (_, e) => contacts.Add(e);

var stationModel = synthetic ? Synthetic.Station() : Load(Path.Combine(meshDir, station + ".txt"));
string stationMesh = synthetic ? Synthetic.Cook(stationModel) : Path.Combine(meshDir, station + ".mesh");
var stationGeo = Physics.LoadTriangleMeshGeometry(stationMesh);
if (synthetic) File.Delete(stationMesh);
var stationBody = world.CreateStatic(stationGeo, Vector3.zero, Quaternion.identity, PhysicsObjectFlags.None);
stationBody.Thing = new Body("station");
var shipModel = synthetic ? Synthetic.Hull(new Vector3(0.6f, 0.1f, 0.5f)) : Load(Path.Combine(meshDir, ship + ".txt"));
var shipGeo = PhysicsAlias.GlobalPhysics.CreateConvexMeshGeometry(shipModel);
Console.WriteLine($"station '{station}': {stationModel.Points.Length} points, bounds {Bounds(stationModel.Points)}");
Console.WriteLine($"ship '{ship}': {shipModel.Points.Length} points, bounds {Bounds(shipModel.Points)}");

// Raycast down the station's +X axis from outside: the first hit is its hull.
var ray = PhysicsAlias.GlobalPhysics.CreateRaycastBuffer<Body>(10);
float far = Bounds(stationModel.Points).max.x * 3f + 10f;
int hits = world.Raycast(ray, new Vector3(far, 0, 0), Vector3.left, far * 2f);
Console.WriteLine($"raycast hits={hits} first distance={(hits > 0 ? ray.Distances[0] : -1):F3} -> hull at x={(hits > 0 ? far - ray.Distances[0] : float.NaN):F3}");
float hullX = hits > 0 ? far - ray.Distances[0] : 1f;

// A dynamic hull like Ship.Create makes it (gravity off, mass from the TTX), teleported a step at a time into the hull.
var body = world.CreateDynamic(new[] { shipGeo }, new Vector3(hullX + 2f, 0, 0), Quaternion.identity,
    PhysicsObjectFlags.DisableGravity, 1f, 2);
float damping = float.Parse(Environment.GetEnvironmentVariable("DAMPING") ?? "0", System.Globalization.CultureInfo.InvariantCulture);
if (damping > 0) { ((DynamicObject)body).LinearDamping = damping; ((DynamicObject)body).AngularDamping = damping; Console.WriteLine($"damping {damping}"); }
body.Thing = new Body("ship");
var api = PhysicsAlias.API;
for (int step = 0; step < 12; step++)
{
    float x = hullX + 1.0f - step * 0.1f;
    ((DynamicObject)body).Transform = new APITrans(new Vector3(x, 0, 0), Quaternion.identity);
    contacts.Clear();
    world.Step(0.02f);
    var t = ((DynamicObject)body).Transform;
    Vector3 v = ((DynamicObject)body).LinearVelocity;
    string deepest = contacts.Count == 0 ? "-" : contacts.OrderBy(c => c.separation).First() is var d
        ? $"sep {d.separation:F4} n ({d.normal.x:F2},{d.normal.y:F2},{d.normal.z:F2})" : "-";
    Console.WriteLine($"step {step,2}: set x={x:F3} -> body x={t.p.x:F3} vel=({v.x:F2},{v.y:F2},{v.z:F2}) contacts={contacts.Count} deepest {deepest}");
}
// Ship into ship: a still dynamic hull (an idle NPC) and a manual hull teleported through it along +X.
if (Environment.GetEnvironmentVariable("SHIPSHIP") is { Length: > 0 } other)
{
    var otherModel = synthetic ? Synthetic.Hull(new Vector3(2.3f, 0.45f, 1.8f)) : Load(Path.Combine(meshDir, other + ".txt"));
    var otherGeo = PhysicsAlias.GlobalPhysics.CreateConvexMeshGeometry(otherModel);
    var ob = Bounds(otherModel.Points);
    Console.WriteLine($"other '{other}': {otherModel.Points.Length} points, bounds {ob}");
    var still = world.CreateDynamic(new[] { otherGeo }, new Vector3(0, 500, 0), Quaternion.identity,
        PhysicsObjectFlags.DisableGravity, 4f, 3);
    still.Thing = new Body("still");
    if (damping > 0) { ((DynamicObject)still).LinearDamping = damping; ((DynamicObject)still).AngularDamping = damping; }
    int settle = int.Parse(Environment.GetEnvironmentVariable("SETTLE") ?? "0");
    for (int i = 0; i < settle; i++) world.Step(0.02f); // let it fall asleep
    float startX = ob.min.x - 1.5f;
    for (int step = 0; step < 40; step++)
    {
        float x = startX + step * 0.05f;
        ((DynamicObject)body).Transform = new APITrans(new Vector3(x, 500, 0), Quaternion.identity);
        if (Environment.GetEnvironmentVariable("REPOSE_STILL") == "1")
            ((DynamicObject)still).Transform = new APITrans(new Vector3(0, 500, 0), Quaternion.identity);
        contacts.Clear();
        world.Step(0.02f);
        var sp = ((DynamicObject)still).Transform.p;
        string deepest = contacts.Count == 0 ? "-" : contacts.OrderBy(c => c.separation).First() is var d
            ? $"sep {d.separation:F4} n ({d.normal.x:F2},{d.normal.y:F2},{d.normal.z:F2}) {d.obj0}/{d.obj1}" : "-";
        Console.WriteLine($"ss {step,2}: ship x={x:F3} still at ({sp.x:F3},{sp.y:F3}) contacts={contacts.Count} deepest {deepest}");
    }
}
// The rest of the API the server leans on: penetration query, world bounds, collision word, scene teardown.
// It needs the wall the ray found (a station with an opening on that axis, such as a shipyard, has none).
if (hits == 0) Console.WriteLine("no wall on the ray: API checks skipped");
else
{
    // The hull just past the wall the ray found (from either side: the real station's ray ends on an inner wall).
    float shipHalf = (Bounds(shipModel.Points).max.x - Bounds(shipModel.Points).min.x) / 2f;
    var inside = new APITrans(new Vector3(hullX + shipHalf - 0.05f, 0, 0), Quaternion.identity);
    var origin = new APITrans(Vector3.zero, Quaternion.identity);
    var pen = world.ComputePenetration(shipGeo, stationGeo, inside, origin);
    var none = world.ComputePenetration(shipGeo, stationGeo, new APITrans(new Vector3(far, 0, 0), Quaternion.identity), origin);
    Console.WriteLine($"penetration in the hull: dir ({pen.x:F2},{pen.y:F2},{pen.z:F2}) depth {pen.w:F4}; far away: " +
                      $"({none.x},{none.y},{none.z},{none.w})");
    var dyn = (DynamicObject)body;
    dyn.Transform = inside;
    var b = dyn.GetWorldBounds();
    Console.WriteLine($"bounds at x={inside.p.x:F3}: ({b.minimum.x:F3}..{b.maximum.x:F3}, {b.minimum.y:F3}..{b.maximum.y:F3})");
    dyn.Word = 0; // the station's group: the pair is killed
    contacts.Clear();
    world.Step(0.02f);
    int killed = contacts.Count;
    dyn.Word = 2;
    dyn.Transform = inside;
    contacts.Clear();
    world.Step(0.02f);
    Console.WriteLine($"contacts in the hull with the station's word: {killed}, with its own word back: {contacts.Count}");
    world.Destroy();
    var after = dyn.Transform; // a body of a destroyed scene: an error line, zeros, no crash
    var again = PhysicsWorldFactory.CreateWorld(Vector3.zero, ccd: true);
    again.Create();
    again.CreateDynamic(new[] { shipGeo }, Vector3.zero, Quaternion.identity, PhysicsObjectFlags.DisableGravity, 1f, 5).Thing = new Body("again");
    again.Step(0.02f);
    Console.WriteLine($"after the scene went: pose ({after.p.x},{after.p.y},{after.p.z}); a new scene steps");
    var shipBounds = Bounds(shipModel.Points);
    bool boundsHoldHull = b.maximum.x - b.minimum.x >= shipBounds.max.x - shipBounds.min.x;
    if (killed != 0 || contacts.Count == 0 || pen.w <= 0 || none.w != 0 || !boundsHoldHull) { Console.WriteLine("FAIL"); return 1; }
}
Console.WriteLine("OK");
return 0;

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

static (Vector3 min, Vector3 max) Bounds(Vector3[] p) =>
    (new Vector3(p.Min(v => v.x), p.Min(v => v.y), p.Min(v => v.z)), new Vector3(p.Max(v => v.x), p.Max(v => v.y), p.Max(v => v.z)));

class Body(string name) : IThing { public IThingType ThingType => null; public override string ToString() => name; }
class Model : IModelData { public int[] Triangles { get; set; } public Vector3[] Points { get; set; } }

static class Synthetic
{
    // A closed box 35 x 35 x 30 units like a small station, each face an 8 x 8 grid of quads wound outwards.
    public static IModelData Station()
    {
        var half = new Vector3(17.5f, 17.5f, 15f);
        const int n = 8;
        var pts = new List<Vector3>(); var tris = new List<int>();
        for (int a = 0; a < 3; a++)
        for (int sign = -1; sign <= 1; sign += 2)
        {
            int u = (a + 1) % 3, v = (a + 2) % 3, start = pts.Count;
            for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n; j++)
            {
                var p = Vector3.zero;
                p[a] = sign * half[a];
                p[u] = (2f * i / n - 1) * half[u];
                p[v] = (2f * j / n - 1) * half[v];
                pts.Add(p);
            }
            for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
            {
                int p00 = start + i * (n + 1) + j, p10 = p00 + n + 1, p01 = p00 + 1, p11 = p10 + 1;
                // (p10 - p00) x (p11 - p00) points along +a: keep that order on the + face, flip it on the - face.
                if (sign > 0) tris.AddRange(new[] { p00, p10, p11, p00, p11, p01 });
                else tris.AddRange(new[] { p00, p11, p10, p00, p01, p11 });
            }
        }
        return new Model { Points = pts.ToArray(), Triangles = tris.ToArray() };
    }

    // A box hull with a nose, half extents h.
    public static IModelData Hull(Vector3 h)
    {
        var pts = new List<Vector3>();
        for (int i = 0; i < 8; i++) pts.Add(new Vector3((i & 1) == 0 ? -h.x : h.x, (i & 2) == 0 ? -h.y : h.y, (i & 4) == 0 ? -h.z : h.z));
        pts.Add(new Vector3(0, 0, h.z * 1.6f));
        return new Model { Points = pts.ToArray(), Triangles = Array.Empty<int>() };
    }

    // Cooks it the way the server's meshes are cooked (BVH33, PhysXSharpNative createTriangleMesh) to a temp file.
    public static string Cook(IModelData m)
    {
        string path = Path.Combine(Path.GetTempPath(), $"physxsharp-smoke-{Environment.ProcessId}.mesh");
        var v = m.Points.SelectMany(p => new[] { p.x, p.y, p.z }).ToArray();
        createTriangleMesh(path, v, m.Points.Length, m.Triangles.Select(i => (uint)i).ToArray(), m.Triangles.Length / 3);
        return path;
    }

    [DllImport("PhysXSharpNative")]
    static extern void createTriangleMesh(string name, float[] vertices, int pointsCount, uint[] indices, int triCount);
}
