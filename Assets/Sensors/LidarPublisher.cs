using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using RosMessageTypes.Nav;
using RosMessageTypes.Geometry;
using RosMessageTypes.BuiltinInterfaces;
public class LidarPublisher : MonoBehaviour
{
    [Header("ROS")]
    public string topicName = "/scan";
    public string frameId = "lidar_link";
    public float publishRate = 10f;

    [Header("LiDAR")]
    public int numRays = 360;
    public float maxDistance = 10f;
    public float minDistance = 0.1f;

    private ROSConnection ros;
    private float timer;

    /* -------------------- ROS TIME -------------------- */
    private TimeMsg GetROSTime()
    {
        double t = Time.timeAsDouble;
        int sec = (int)t;
        uint nanosec = (uint)((t - sec) * 1e9);
        return new TimeMsg(sec, nanosec);
    }

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<LaserScanMsg>(topicName);
    }

    void FixedUpdate()
    {
        timer += Time.fixedDeltaTime;
        if (timer >= 1f / publishRate)
        {
            timer = 0f;
            PublishScan();
        }
    }

    void PublishScan()
    {
        float[] ranges = new float[numRays];
        float angleIncrement = 360f / numRays;

        for (int i = 0; i < numRays; i++)
        {
            float angle = i * angleIncrement;
            Vector3 dir = Quaternion.Euler(0f, angle, 0f) * transform.forward;

            if (Physics.Raycast(transform.position, dir, out RaycastHit hit, maxDistance))
            {
                ranges[i] = Mathf.Clamp(hit.distance, minDistance, maxDistance);
            }
            else
            {
                ranges[i] = maxDistance;
            }
        }

        LaserScanMsg scanMsg = new LaserScanMsg
        {
            header = new HeaderMsg
            {
                stamp = GetROSTime(),
                frame_id = frameId
            },
            angle_min = 0f,
            angle_max = 2 * Mathf.PI,
            angle_increment = (2 * Mathf.PI) / numRays,
            range_min = minDistance,
            range_max = maxDistance,
            ranges = ranges,
            intensities = new float[numRays],
            time_increment = 0f,
            scan_time = 1f / publishRate
        };

        ros.Publish(topicName, scanMsg);
    }
}
