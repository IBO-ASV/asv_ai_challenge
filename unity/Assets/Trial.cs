using System;
using System.IO;
using UnityEngine;

// Lockstep ENU surface craft. Unity x=east, z=north, positive ROS yaw turns left.
public sealed class Trial : MonoBehaviour
{
    [Serializable] class StartState { public float yaw, windEast, windNorth; }
    [Serializable] class Command { public float left, right; }
    [Serializable] class State { public float east, north, yaw, yaw_rate; public int collisions; }
    Rigidbody hull;
    int collisions;

    void OnCollisionEnter(Collision collision) { collisions++; }

    void Start()
    {
        try { Run(); Application.Quit(0); }
        catch (Exception ex) { Debug.LogException(ex); Application.Quit(1); }
    }

    void Run()
    {
        using (var input = new StreamReader(Console.OpenStandardInput()))
        using (var output = new StreamWriter(Console.OpenStandardOutput()) { AutoFlush = true })
        {
            var config = JsonUtility.FromJson<StartState>(input.ReadLine());
            Physics.simulationMode = SimulationMode.Script;
            gameObject.AddComponent<BoxCollider>().size = new Vector3(2.4f, 1, 4.5f);
            hull = gameObject.AddComponent<Rigidbody>();
            hull.mass = 200;
            hull.useGravity = false;
            hull.constraints = RigidbodyConstraints.FreezePositionY |
                RigidbodyConstraints.FreezeRotationX | RigidbodyConstraints.FreezeRotationZ;
            hull.rotation = Quaternion.Euler(0, 90 - config.yaw * Mathf.Rad2Deg, 0);
            // Bound the practice basin. A contact entry counts once until separation.
            foreach (int sign in new int[] { -1, 1 })
            {
                Wall(new Vector3(120*sign,0,0), new Vector3(1,2,240));
                Wall(new Vector3(0,0,120*sign), new Vector3(240,2,1));
            }
            Physics.SyncTransforms();
            while (true)
            {
                var f = transform.forward;
                output.WriteLine("ASV " + JsonUtility.ToJson(new State { east=hull.position.x, north=hull.position.z,
                    yaw=Mathf.Atan2(f.z,f.x), yaw_rate=-hull.angularVelocity.y, collisions=collisions }));
                var line = input.ReadLine();
                if (line == null || line == "stop") return;
                var cmd = JsonUtility.FromJson<Command>(line);
                for (int i=0; i<10; i++)
                {
                    f = transform.forward;
                    var r = transform.right;
                    hull.AddForceAtPosition(f * cmd.left, hull.position - r * 1.0f);
                    hull.AddForceAtPosition(f * cmd.right, hull.position + r * 1.0f);
                    float u = Vector3.Dot(hull.velocity, f), v = Vector3.Dot(hull.velocity, r);
                    hull.AddForce(new Vector3(config.windEast,0,config.windNorth)
                        - f * (45 + 18*Mathf.Abs(u))*u - r * (110 + 65*Mathf.Abs(v))*v);
                    hull.AddTorque(Vector3.up * (-150 * hull.angularVelocity.y));
                    Physics.Simulate(.02f);
                }
            }
        }
    }

    static void Wall(Vector3 position, Vector3 size)
    {
        var wall = new GameObject("Basin edge");
        wall.transform.position = position;
        wall.AddComponent<BoxCollider>().size = size;
    }
}
