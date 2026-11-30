using System;
using UnityEngine;
using UnityEngine.InputSystem;

// Explicit actions register the OpenXR HMD/controller bindings rather than relying on legacy polling.
public sealed class QuestTrackingInput : IDisposable
{
    readonly InputAction position=new InputAction("Head position",InputActionType.Value,"<XRHMD>/centerEyePosition",expectedControlType:"Vector3");
    readonly InputAction rotation=new InputAction("Head rotation",InputActionType.Value,"<XRHMD>/centerEyeRotation",expectedControlType:"Quaternion");
    readonly InputAction tracked=new InputAction("Head tracked",InputActionType.Button,"<XRHMD>/isTracked");
    readonly InputAction presence=new InputAction("Head presence",InputActionType.Button,"<XRHMD>/UserPresence");
    readonly InputAction grip=new InputAction("Enable head",InputActionType.Button,"<XRController>{RightHand}/gripPressed");
    readonly InputAction recenter=new InputAction("Recenter head input",InputActionType.Button,"<XRController>{RightHand}/primaryButton");
    public QuestTrackingInput() { position.Enable(); rotation.Enable(); tracked.Enable(); presence.Enable(); grip.Enable(); recenter.Enable(); }
    public bool Grip => grip.IsPressed();
    public bool Recenter => recenter.IsPressed();
    public bool PresenceKnown => presence.controls.Count>0;
    public bool Present => presence.IsPressed();
    public bool Read(out Vector3 p,out Quaternion q)
    {
        p=position.ReadValue<Vector3>(); q=rotation.ReadValue<Quaternion>();
        return tracked.IsPressed() && position.controls.Count>0 && rotation.controls.Count>0
            && float.IsFinite(p.x) && float.IsFinite(p.y) && float.IsFinite(p.z)
            && q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w>.9f;
    }
    public void Dispose() { position.Dispose(); rotation.Dispose(); tracked.Dispose(); presence.Dispose(); grip.Dispose(); recenter.Dispose(); }
}
