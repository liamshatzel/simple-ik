using UnityEngine;
using System.Collections;

public class LegController : MonoBehaviour
{
    // Leg Controller:
    [SerializeField]
    LegMover leftLeg;
    
    [SerializeField]
    LegMover rightLeg;

    void Awake()
    {
        StartCoroutine(LegUpdateCoroutine());
    }

    // Start is called once before the first execution of Update after the MonoBehaviour is created
    void Start()
    {
        
    }

    // Update is called once per frame
    void Update()
    {
        
    }

    IEnumerator LegUpdateCoroutine()
    {
        while (true)
        {
            leftLeg.TryMove();
            yield return new WaitUntil(() => !leftLeg.isMoving);

            rightLeg.TryMove();
            yield return new WaitUntil(() => !rightLeg.isMoving);
        }

    }

}
