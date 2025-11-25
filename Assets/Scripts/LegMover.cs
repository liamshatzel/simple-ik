using UnityEngine;
using System.Collections;

public class LegMover : MonoBehaviour
{
    [SerializeField]
    Transform homeTransform;

    float moveDistance = 7f;

    float moveDuration = 2f;

    float stepOvershootFraction = 0.8f;
    
    float stepHeight = 1.5f;

    public bool isMoving = false;

    // Start is called once before the first execution of Update after the MonoBehaviour is created
    void Start()
    {
        
    }

    // Update is called once per frame
    void Update()
    {
     //TryMove();    
    }

    public void TryMove()
    {
        if (isMoving) return;

        float distanceFromHome = Vector3.Distance(transform.position, homeTransform.position);

        if(distanceFromHome > moveDistance)
        {
            StartCoroutine(Move());
        }
    }

    IEnumerator Move()
    {
        isMoving = true;

        Quaternion startRot = transform.rotation;
        Vector3 startPoint = transform.position;

        Quaternion endRot = homeTransform.rotation;


        Vector3 towardHome = (homeTransform.position - transform.position).normalized;

        float overshootDistance = moveDistance * stepOvershootFraction;
        Vector3 overshootVector = towardHome * overshootDistance; 

        Vector3 endPoint = homeTransform.position + overshootVector;

        Vector3 centerPoint = (startPoint + endPoint) / 2f;
        
        centerPoint += homeTransform.up * Vector3.Distance(startPoint, endPoint) * stepHeight;

        float elapsed = 0f;

        //NOTE: Move by 11 for smooth movement?

        do
        {
            elapsed += Time.deltaTime;
            float normalizedTime = elapsed / moveDuration;

            normalizedTime = Easing.EaseInOutCubic(normalizedTime);

            // Quadratic bezier curve
            transform.position = 
                Vector3.Lerp(
                    Vector3.Lerp(startPoint, centerPoint, normalizedTime),
                    Vector3.Lerp(centerPoint, endPoint, normalizedTime),
                    normalizedTime
                );


            //transform.position = Vector3.Lerp(startPoint, endPoint, normalizedTime);
            transform.rotation = Quaternion.Slerp(startRot, endRot, normalizedTime);

            yield return null;
        } 
        while (elapsed < moveDuration);

        isMoving = false;
    }
}
