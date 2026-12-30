using System;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace CartPolePhysics.DoublePole;

/// <summary>
/// Equations of motion for a cart with two independently hinged poles. See equations (50) and (51) in
/// <see href="https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html">Equations of Motion for the Cart and Pole Control Task</see>.
/// </summary>
/// <typeparam name="T">The floating-point type used for parameters and state.</typeparam>
public class CartDoublePoleEquations<T>
    where T : IFloatingPointIeee754<T>
{
    readonly T g;
    readonly T m;
    readonly T m2;
    readonly T m_sigma;
    readonly T r;
    readonly T r2;
    readonly T b_p1;
    readonly T b_p2;
    readonly T b_c;

    /// <summary>
    /// Constructs the model with the default cart and pole parameters.
    /// </summary>
    public CartDoublePoleEquations()
        : this(
            g: T.CreateChecked(9.8),
            m: T.CreateChecked(0.1),
            m2: T.CreateChecked(0.01),
            m_c: T.One,
            r: T.CreateChecked(0.5),
            r2: T.CreateChecked(0.05),
            b_p1: T.CreateChecked(0.001),
            b_p2: T.CreateChecked(0.001),
            b_c: T.CreateChecked(0.1))
    {}

    /// <summary>
    /// Constructs the model with the supplied physical parameters.
    /// </summary>
    /// <param name="g">Magnitude of gravitational acceleration (m/s²).</param>
    /// <param name="m">Mass of pole 1 (kg).</param>
    /// <param name="m2">Mass of pole 2 (kg).</param>
    /// <param name="m_c">Mass of the cart (kg).</param>
    /// <param name="r">Distance from the pivot to pole 1's centre of mass (m).</param>
    /// <param name="r2">Distance from the pivot to pole 2's centre of mass (m).</param>
    /// <param name="b_p1">Linear damping coefficient for pole 1's pivot (N m s/rad).</param>
    /// <param name="b_p2">Linear damping coefficient for pole 2's pivot (N m s/rad).</param>
    /// <param name="b_c">Linear cart-track damping coefficient (N s/m).</param>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="m"/>, <paramref name="m2"/>, <paramref name="m_c"/>, <paramref name="r"/>
    /// and <paramref name="r2"/> must be finite and greater than zero.
    /// </exception>
    public CartDoublePoleEquations(
        T g,
        T m,
        T m2,
        T m_c,
        T r,
        T r2,
        T b_p1,
        T b_p2,
        T b_c)
    {
        ParameterValidation.CheckPositiveFinite(m, nameof(m));
        ParameterValidation.CheckPositiveFinite(m2, nameof(m2));
        ParameterValidation.CheckPositiveFinite(m_c, nameof(m_c));
        ParameterValidation.CheckPositiveFinite(r, nameof(r));
        ParameterValidation.CheckPositiveFinite(r2, nameof(r2));

        this.g = g;
        this.m = m;
        this.m2 = m2;
        m_sigma = m + m2 + m_c;
        this.r = r;
        this.r2 = r2;
        this.b_p1 = b_p1;
        this.b_p2 = b_p2;
        this.b_c = b_c;
    }

    /// <summary>
    /// Calculates the cart's horizontal acceleration and both poles' angular accelerations.
    /// </summary>
    /// <param name="state">The six values described by <see cref="CartDoublePolePhysics{T}.State"/>.</param>
    /// <param name="f">Horizontal force on the cart (N), positive to the right.</param>
    /// <param name="xa">Cart acceleration (m/s²), positive to the right.</param>
    /// <param name="thetaa1">Pole 1 angular acceleration (rad/s²), positive clockwise.</param>
    /// <param name="thetaa2">Pole 2 angular acceleration (rad/s²), positive clockwise.</param>
    /// <exception cref="ArgumentException"><paramref name="state"/> must contain exactly six elements.</exception>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void CalcAccelerations(
        ReadOnlySpan<T> state,
        T f,
        out T xa,
        out T thetaa1,
        out T thetaa2)
    {
        StateValidation.CheckLength(state.Length, CartDoublePolePhysics<T>.StateSize, nameof(state));

        T xv = state[1];
        T theta = state[2];
        T thetav = state[3];
        T theta2 = state[4];
        T thetav2 = state[5];

        (T sin_theta, T cos_theta) = T.SinCos(theta);
        T cos_theta_sqr = cos_theta * cos_theta;
        T thetav_sqr = thetav * thetav;

        (T sin_theta2, T cos_theta2) = T.SinCos(theta2);
        T cos_theta2_sqr = cos_theta2 * cos_theta2;
        T thetav2_sqr = thetav2 * thetav2;

        T three = T.CreateChecked(3);
        T four = T.CreateChecked(4);
        T threeQuarters = three / four;

        // Cart acceleration, equation (50).
        T cartAcceleration = (f + (m*r*thetav_sqr*sin_theta) + (m2*r2*thetav2_sqr*sin_theta2) - b_c*xv
            - threeQuarters*g*((m*sin_theta*cos_theta) + (m2*sin_theta2*cos_theta2))
            + threeQuarters*(((b_p1*thetav*cos_theta)/r) + ((b_p2*thetav2*cos_theta2)/r2)))
            / (m_sigma - threeQuarters*((m*cos_theta_sqr) + (m2*cos_theta2_sqr)));

        // Use the local for both poles because xa and thetaa1 can share a variable.
        xa = cartAcceleration;

        // Pole angular accelerations, equation (51).
        thetaa1 = (three/(four*r)) * (g*sin_theta - cartAcceleration*cos_theta - (b_p1*thetav)/(m*r));
        thetaa2 = (three/(four*r2)) * (g*sin_theta2 - cartAcceleration*cos_theta2 - (b_p2*thetav2)/(m2*r2));
    }

    internal void CalcDerivative(ReadOnlySpan<T> state, T f, Span<T> derivative)
    {
        CalcAccelerations(state, f, out T xa, out T thetaa1, out T thetaa2);

        derivative[0] = state[1];
        derivative[1] = xa;
        derivative[2] = state[3];
        derivative[3] = thetaa1;
        derivative[4] = state[5];
        derivative[5] = thetaa2;
    }
}
