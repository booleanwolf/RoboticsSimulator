using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using RosMessageTypes.Nav;
using RosMessageTypes.Geometry;
using RosMessageTypes.BuiltinInterfaces;

public class CameraPublisher : MonoBehaviour
{
    [Header("ROS Settings")]
    public string imageTopic = "/camera/image_raw";
    public string cameraInfoTopic = "/camera/camera_info";
    public string frameId = "camera_link";
    public float publishRate = 10f; // Hz

    private ROSConnection ros;
    private Camera cam;
    private RenderTexture renderTexture;
    private Texture2D texture2D;
    private float timer;

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();

        // Register ROS topics
        ros.RegisterPublisher<ImageMsg>(imageTopic);
        ros.RegisterPublisher<CameraInfoMsg>(cameraInfoTopic);

        // Find the Camera in children
        cam = GetComponentInChildren<Camera>();
        if (cam == null)
        {
            Debug.LogError("No Camera component found in children!");
            return;
        }

        // Setup RenderTexture
        renderTexture = new RenderTexture(cam.pixelWidth, cam.pixelHeight, 24);
        cam.targetTexture = renderTexture;

        texture2D = new Texture2D(cam.pixelWidth, cam.pixelHeight, TextureFormat.RGB24, false);
    }

    void FixedUpdate()
    {
        timer += Time.fixedDeltaTime;
        if (timer >= 1f / publishRate)
        {
            timer = 0f;
            PublishCamera();
        }
    }

    void PublishCamera()
    {
        // Render the camera to Texture2D
        RenderTexture.active = renderTexture;
        cam.Render();
        texture2D.ReadPixels(new Rect(0, 0, renderTexture.width, renderTexture.height), 0, 0);
        texture2D.Apply();
        RenderTexture.active = null;

        byte[] imageBytes = texture2D.GetRawTextureData();

        // Publish Image
        ImageMsg imageMsg = new ImageMsg
        {
            header = new HeaderMsg
            {
                stamp = GetROSTime(),
                frame_id = frameId
            },
            height = (uint)texture2D.height,
            width = (uint)texture2D.width,
            encoding = "rgb8",
            is_bigendian = 0,
            step = (uint)(texture2D.width * 3),
            data = imageBytes
        };
        ros.Publish(imageTopic, imageMsg);

        // Publish CameraInfo
        float fx = (cam.pixelWidth / 2f) / Mathf.Tan(cam.fieldOfView * Mathf.Deg2Rad / 2f);
        float fy = fx; // square pixels
        float cx = cam.pixelWidth / 2f;
        float cy = cam.pixelHeight / 2f;

        CameraInfoMsg camInfo = new CameraInfoMsg
        {
            header = new HeaderMsg
            {
                stamp = GetROSTime(),
                frame_id = frameId
            },
            height = (uint)cam.pixelHeight,
            width = (uint)cam.pixelWidth,
            distortion_model = "plumb_bob",
            D = new double[5] { 0, 0, 0, 0, 0 },
            K = new double[9]
            {
                fx, 0, cx,
                0, fy, cy,
                0, 0, 1
            },
            R = new double[9]
            {
                1,0,0,
                0,1,0,
                0,0,1
            },
            P = new double[12]
            {
                fx,0,cx,0,
                0,fy,cy,0,
                0,0,1,0
            }
        };
        ros.Publish(cameraInfoTopic, camInfo);
    }

    // Convert Unity time to ROS TimeMsg
    private TimeMsg GetROSTime()
    {
        double t = Time.timeAsDouble;
        int sec = (int)t;
        uint nanosec = (uint)((t - sec) * 1e9);
        return new TimeMsg(sec, nanosec);
    }
}