using UnityEngine;

public class PlayerMovement : MonoBehaviour
{
    [Tooltip("Movement speed in units per second.")]
    public float speed = 5f;

    // Update is called once per frame
    void Update()
    {
        float h = Input.GetAxisRaw("Horizontal"); // left (-1) to right (+1)
        float v = Input.GetAxisRaw("Vertical");   // down (-1) to up (+1)

        Vector3 move = transform.forward * v + transform.right * h;

        if (move.sqrMagnitude > 1f) move.Normalize();

        transform.Translate(move * speed * Time.deltaTime, Space.World);
    }

    void OnDrawGizmosSelected()
    {
        Gizmos.color = Color.green;
        Gizmos.DrawLine(transform.position, transform.position + transform.forward);
    }
}
