using UnityEngine;

// A fresh clutch reference avoids clipping absolute headset headings before
// the bridge can calculate the requested movement. Unwrap before clamping.
public sealed class QuestHeadAngles
{
    Quaternion reference=Quaternion.identity;
    float previousYaw,unwrappedYaw;

    public void Calibrate(Quaternion rotation)
    {
        reference=rotation;
        previousYaw=unwrappedYaw=0;
    }

    public Vector2 Read(Quaternion rotation)
    {
        Vector3 direction=Quaternion.Inverse(reference)*rotation*Vector3.forward;
        float yaw=Mathf.Atan2(direction.x,direction.z)*Mathf.Rad2Deg;
        unwrappedYaw+=Mathf.DeltaAngle(previousYaw,yaw);
        previousYaw=yaw;
        return new Vector2(Mathf.Clamp(unwrappedYaw*Mathf.Deg2Rad,-1.1f,1.1f),
            Mathf.Clamp(-Mathf.Asin(Mathf.Clamp(direction.y,-1,1)),-.7f,.7f));
    }
}
