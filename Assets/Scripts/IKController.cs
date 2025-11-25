using UnityEngine;
using System.Collections.Generic;
using static UnityEngine.Random;
using System.Collections;

public class IKController : MonoBehaviour
{

    public List<Joint> Joints = new List<Joint>();

    [SerializeField]
    public Transform torso;

    public GameObject footTarget;

    public GameObject moveTarget;

    public float[] angles;
    // Preallocated arrays to avoid per-frame allocations
    private Vector3[] _positionsCache;
    private Vector3[] _axisWorldCache;

    // Tunable inspector fields for the Jacobian solver
    public float jacobianLearningRate = 0.5f;
    public int jacobianMaxIters = 8;
    public float jacobianThreshold = 0.1f;
    public float jacobianMaxDeltaDeg = 5f; // degrees per inner-step

    // Track previous moveTarget position for torso movement
    private Vector3 _prevMoveTargetPos;

 
    // Start is called once before the first execution of Update after the MonoBehaviour is created
    void Start()
    {
        Joints = new List<Joint>(GetComponentsInChildren<Joint>()); 

        //Strip last two items from array (foot bones)
        Joints.RemoveRange(Joints.Count - 2, 2);
        
        //Reverse array to go from ankle to hip
        //Joints.Reverse();

        angles = new float[Joints.Count];

    // allocate caches sized to joint count
    _positionsCache = new Vector3[Joints.Count];
    _axisWorldCache = new Vector3[Mathf.Max(1, Joints.Count)];

        for(int i = 0; i < angles.Length; i++)
        {
           angles[i] = Joints[i].transform.localEulerAngles.x;
        }
        ForwardKinematics(angles);

        // Initialize previous moveTarget position
        if (moveTarget != null)
            _prevMoveTargetPos = moveTarget.transform.position;
    }

    // Update is called once per frame
    void Update()
    {

        //TORSO MOVEMENT:
        Quaternion currentRotation = torso.localRotation;
        torso.localRotation = Quaternion.identity;

        Vector3 targetWorldLookDir = moveTarget.transform.position - torso.position; 
        Vector3 targetLocalLookDir = torso.InverseTransformDirection(targetWorldLookDir);


        //TODO: Fix rotation
        targetLocalLookDir = Vector3.RotateTowards(Vector3.forward, targetLocalLookDir, Mathf.Deg2Rad * 45f, 0f);

        Vector3 lookNoY = new Vector3(targetLocalLookDir.x, 0, targetLocalLookDir.z);

        Quaternion targetRotation = Quaternion.LookRotation(lookNoY, Vector3.up);

        float speed = 5f;
        torso.rotation = Quaternion.Slerp(currentRotation, targetRotation, 1 - Mathf.Exp(-speed * Time.deltaTime));

        //Move torso position by moveTarget move dist:
        if (moveTarget != null && torso != null)
        {
            Vector3 moveDelta = moveTarget.transform.position - _prevMoveTargetPos;
            torso.position += moveDelta;
            _prevMoveTargetPos = moveTarget.transform.position;
        }

        //IK SOLVER/LEG MOVEMENT: (use faster Jacobian-transpose solver)
        InverseKinematicsJacobian(footTarget.transform.position, angles);
        for(int i = 0; i < Joints.Count; i++)
        {
            Joints[i].transform.localEulerAngles = new Vector3(angles[i], 0, 0);
        }
        
    }

    // Faster Jacobian-transpose IK solver (updates angles[] in-place)
    // Uses analytical partial derivatives (dP/dtheta) instead of finite differences.
    public void InverseKinematicsJacobian(Vector3 target, float[] angles)
    {
        int n = Joints.Count;
        if (n < 2) return;

        // use inspector-configurable parameters
        float threshold = jacobianThreshold;
        float learningRate = jacobianLearningRate;
        int maxIters = jacobianMaxIters;
        float maxDelta = Mathf.Abs(jacobianMaxDeltaDeg);

        for (int iter = 0; iter < maxIters; iter++)
        {
            // Build joint positions and world-space axes using the current angles
            Vector3[] positions = _positionsCache;
            Vector3[] axisWorld = _axisWorldCache;

            positions[0] = Joints[0].transform.position;
            Quaternion rot = Quaternion.identity;

            // Note: angles[j] rotates joint j and affects position of joint j+1
            for (int j = 0; j < n - 1; j++)
            {
                // axis for joint j in world space before applying its angle
                axisWorld[j] = rot * Joints[j].Axis;

                // apply joint j's rotation
                rot *= Quaternion.AngleAxis(angles[j], Joints[j].Axis);

                // compute position of next joint
                positions[j + 1] = positions[j] + rot * Joints[j + 1].StartOffset;
            }

            Vector3 endPos = positions[n - 1];
            Vector3 error = target - endPos;
            float errMag = error.magnitude;

            if (float.IsNaN(errMag) || float.IsInfinity(errMag))
            {
                Debug.LogWarning("IK: error magnitude invalid (NaN/Inf). Aborting Jacobian step.");
                break;
            }

            if (errMag < threshold) break; // close enough

            // Jacobian-transpose update
            // iterate from end effector back to root 
            for (int k = n - 2; k >= 0; k--)
            {
                // derivative of end effector position w.r.t angle at joint k
                Vector3 r = endPos - positions[k];
                Vector3 dPdTheta = Vector3.Cross(axisWorld[k], r);

                float denom = dPdTheta.sqrMagnitude + 1e-6f; // avoid divide by zero

                float raw = Vector3.Dot(dPdTheta, error) / denom;
                float delta = learningRate * raw;

                // clamp change to reasonable degrees per step
                delta = Mathf.Clamp(delta, -maxDelta, maxDelta);

                angles[k] += delta;

                // Apply joint limits 
                if (k == 0)
                {
                    angles[k] = Mathf.Clamp(angles[k], -80f, 80f);
                }
                else if (k == 1)
                {
                    angles[k] = Mathf.Clamp(angles[k], 0f, 150f);
                }
                else if (k == 2)
                {
                    angles[k] = Mathf.Clamp(angles[k], -40f, 45f);
                }
            }
        }
    }

    public Vector3 ForwardKinematics(float[] angles)
    {

        Vector3 prevPoint = Joints[0].transform.position;
        Quaternion rotation = Quaternion.identity;
        for(int i = 1; i < Joints.Count; i++)
        {
            rotation *= Quaternion.AngleAxis(angles[i-1], Joints[i-1].Axis);
            Vector3 nextPoint = prevPoint + rotation * Joints[i].StartOffset;
            prevPoint = nextPoint;
        }
        return prevPoint;
    }

    public float PartialGradient(Vector3 target, float[] angles, int i)
    {
        float sampleDistance = 0.1f;
        float angle = angles[i];

        //Gradient = F(x + h) - F(x) / h, h = sample distance 
        float f_x = DistanceFromTarget(target, angles);
        angles[i] += sampleDistance; //Sample distance (h)
        float f_x_plus_d = DistanceFromTarget(target, angles);

        float gradient = (f_x_plus_d - f_x) / sampleDistance;

        angles[i] = angle; //Reset angle

        return gradient;
    }

    public void InverseKinematics(Vector3 target, float[] angles)
    {
        float learningRate = 5f;
        float threshold = 0.1f;

        if(DistanceFromTarget(target, angles) < threshold)
        {
            return; //Close enough (should replace with adaptive learning rate)
        }

        for (int i = Joints.Count - 1; i >= 0; i--)
        {
            // Solution -= LearningRate * Gradient
            float gradient = PartialGradient(target, angles, i);
            angles[i] -= learningRate * gradient;

            // Hip = index 0, Knee = index 1, Ankle = index 2
            if(i == 0)
            {
                angles[i] = Mathf.Clamp(angles[i], -80f, 80f);
            }
            else if(i == 1)
            {
                angles[i] = Mathf.Clamp(angles[i], 0f, 150f);
            }
            else if(i == 2)
            {
                angles[i] = Mathf.Clamp(angles[i], -40f, 45f);
            }
        }

        if(DistanceFromTarget(target, angles) < threshold)
        {
            return; 
        }
    }

    public float DistanceFromTarget(Vector3 target, float[] angles)
    {
        Vector3 point = ForwardKinematics(angles);
        return Vector3.Distance(point, target);
    }
}
