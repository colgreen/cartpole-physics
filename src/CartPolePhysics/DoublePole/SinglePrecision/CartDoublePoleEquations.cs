using System;

namespace CartPolePhysics.DoublePole.SinglePrecision;

/// <summary>
/// Encapsulates the equations of motion for the cart-pole model with two poles.
/// See https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html for a derivation and exploration of these equations.
/// </summary>
public class CartDoublePoleEquations
{
    /// <summary>
    /// Gravitational acceleration (in m/s^2). Here g is taken to be the directionless magnitude of the acceleration
    /// caused by gravity (i.e. approximately 9.8 m/s^2 for gravity on Earth). The direction of gravitational acceleration
    /// is taken into account in the formulation of the equations, therefore the sign of g is positive.
    /// </summary>
    readonly float g = 9.8f;
    /// <summary>
    /// Mass of pole 1 (in kilograms).
    /// </summary>
    readonly float m = 0.1f;
    /// <summary>
    /// Mass of pole 2 (in kilograms).
    /// </summary>
    readonly float m2 = 0.01f;
    /// <summary>
    /// Mass of the cart (in kilograms).
    /// </summary>
    readonly float m_c = 1f;
    /// <summary>
    /// Distance from the pivot to pole 1's centre of mass (in metres).
    /// </summary>
    readonly float r = 0.5f;
    /// <summary>
    /// Distance from the pivot to pole 2's centre of mass (in metres).
    /// </summary>
    readonly float r2 = 0.05f;
    /// <summary>
    /// Linear damping coefficient for pole 1's pivot (in N m s/rad).
    /// </summary>
    readonly float b_p1 = 0.001f;
    /// <summary>
    /// Linear damping coefficient for pole 2's pivot (in N m s/rad).
    /// </summary>
    readonly float b_p2 = 0.001f;
    /// <summary>
    /// Linear cart-track damping coefficient (in N s/m).
    /// </summary>
    readonly float b_c = 0.1f;
    /// <summary>
    /// Combined mass of the cart and the two poles.
    /// </summary>
    readonly float m_sigma;

    /// <summary>
    /// Construct with the default cart-pole model parameters.
    /// </summary>
    public CartDoublePoleEquations()
    {
        m_sigma = m + m2 + m_c;
    }

    /// <summary>
    /// Construct with the provided cart-pole model parameters.
    /// </summary>
    public CartDoublePoleEquations(
        float g,
        float m,
        float m2,
        float m_c,
        float r,
        float r2,
        float b_p1,
        float b_p2,
        float b_c)
    {
        this.g = g;
        this.m = m;
        this.m2 = m2;
        this.m_c = m_c;
        this.r = r;
        this.r2 = r2;
        this.b_p1 = b_p1;
        this.b_p2 = b_p2;
        this.b_c = b_c;
        this.m_sigma = this.m + this.m2 + this.m_c;
    }

    /// <summary>
    /// Calculate cart acceleration, and pole angular acceleration for a given model state and external horizontal force applied to the cart.
    /// </summary>
    /// <param name="state">The cart-pole model state. The model state variables are:
    ///  [0] x-axis coordinate of the cart (metres).
    ///  [1] x-axis velocity of the cart (m/s).
    ///  [2] Pole 1 angle (radians). Clockwise deviation from the vertical.
    ///  [3] Pole 1 angular velocity (radians/s). Positive is clockwise.
    ///  [4] Pole 2 angle (radians). Clockwise deviation from the vertical.
    ///  [5] Pole 2 angular velocity (radians/s). Positive is clockwise.
    /// <param name="f">The external horizontal force applied to the cart.</param>
    /// <param name="xa">Returns the cart's horizontal acceleration.</param>
    /// <param name="thetaa1">Returns pole 1's angular acceleration.</param>
    /// <param name="thetaa2">Returns pole 2's angular acceleration.</param>
    public void CalcAccelerations(
        float[] state,
        float f,
        out float xa,
        out float thetaa1,
        out float thetaa2)
    {
        // Note. This code is primarily written for clarity rather than execution speed, hence it is probably amenable to being optimised somewhat.

        // Extract state into named variables.
        float xv = state[1];
        float theta = state[2];
        float thetav = state[3];
        float theta2 = state[4];
        float thetav2 = state[5];

        // Precompute some reused values (pole 1).
        float sin_theta = MathF.Sin(theta);
        float cos_theta = MathF.Cos(theta);
        float cos_theta_sqr = cos_theta * cos_theta;
        float thetav_sqr = thetav * thetav;

        // Precompute some reused values (pole 2).
        float sin_theta2 = MathF.Sin(theta2);
        float cos_theta2 = MathF.Cos(theta2);
        float cos_theta2_sqr = cos_theta2 * cos_theta2;
        float thetav2_sqr = thetav2 * thetav2;

        // Calc cart horizontal acceleration.
        xa = (f + (m*r*thetav_sqr*sin_theta) + (m2*r2*thetav2_sqr*sin_theta2) - b_c*xv
            - (3f/4f)*g*((m*sin_theta*cos_theta) + (m2*sin_theta2*cos_theta2))
            + (3f/4f)*(((b_p1*thetav*cos_theta)/r) + ((b_p2*thetav2*cos_theta2)/r2)))
            / (m_sigma - (3f/4f)*((m*cos_theta_sqr) + (m2*cos_theta2_sqr)));

        // Calc pole 1 angular acceleration.
        thetaa1 = (3f/(4f*r)) * (g*sin_theta - xa*cos_theta - ((b_p1 * thetav)/(m*r)));

        // Calc pole 2 angular acceleration.
        thetaa2 = (3f/(4f*r2)) * (g*sin_theta2 - xa*cos_theta2 - ((b_p2 * thetav2)/(m2*r2)));
    }
}
