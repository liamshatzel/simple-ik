using UnityEngine;

public class Joint : MonoBehaviour
{
    public Vector3 Axis;
    public Vector3 StartOffset;

    void Awake() 
    {
        StartOffset = transform.localPosition;
    }
    // Start is called once before the first execution of Update after the MonoBehaviour is created
    void Start()
    {

    }

    // Update is called once per frame
    void Update()
    {
        
    }
}
