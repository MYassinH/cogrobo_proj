using UnityEngine;

public sealed class DesktopPreviewCamera : MonoBehaviour
{
    public float movementSpeed = 1.6f;
    public float mouseSensitivity = 2.0f;
    public bool RobotView { get; private set; }
    public bool RobotPoseFresh => Time.realtimeSinceStartup - robotPoseAt < 0.5f;
    private float yaw, pitch, robotPoseAt = -100f;
    private Vector3 robotPosition, freePosition;
    private Quaternion robotRotation, freeRotation;

    private void Start() { ReadAngles(); }

    private void ReadAngles()
    {
        Vector3 initial = transform.eulerAngles;
        yaw = initial.y;
        pitch = initial.x > 180f ? initial.x - 360f : initial.x;
    }

    public void SetRobotPose(Vector3 position, Quaternion rotation)
    {
        robotPosition = position;
        robotRotation = rotation;
        robotPoseAt = Time.realtimeSinceStartup;
    }

    public void ToggleRobotView()
    {
        if (!RobotView)
        {
            if (!RobotPoseFresh) return;
            freePosition = transform.position;
            freeRotation = transform.rotation;
            RobotView = true;
        }
        else
        {
            RobotView = false;
            transform.SetPositionAndRotation(freePosition, freeRotation);
            ReadAngles();
        }
    }

    private void LateUpdate()
    {
        if (RobotView && RobotPoseFresh)
            transform.SetPositionAndRotation(robotPosition, robotRotation);
    }

    private void Update()
    {
        if (Input.GetKeyDown(KeyCode.R)) ToggleRobotView();
        if (RobotView) return;
        if (Input.GetMouseButton(1))
        {
            yaw += Input.GetAxis("Mouse X") * mouseSensitivity;
            pitch = Mathf.Clamp(pitch - Input.GetAxis("Mouse Y") * mouseSensitivity, -85f, 85f);
            transform.rotation = Quaternion.Euler(pitch, yaw, 0);
        }
        Vector3 direction = Vector3.zero;
        if (Input.GetKey(KeyCode.W)) direction += transform.forward;
        if (Input.GetKey(KeyCode.S)) direction -= transform.forward;
        if (Input.GetKey(KeyCode.D)) direction += transform.right;
        if (Input.GetKey(KeyCode.A)) direction -= transform.right;
        if (Input.GetKey(KeyCode.E)) direction += Vector3.up;
        if (Input.GetKey(KeyCode.Q)) direction -= Vector3.up;
        transform.position += direction.normalized * movementSpeed * Time.deltaTime;
    }
}
