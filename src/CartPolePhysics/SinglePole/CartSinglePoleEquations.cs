using System;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace CartPolePhysics.SinglePole;

/// <summary>
/// Equations of motion for a cart with one pole. See equations (48) and (49) in
/// <see href="https://sharpneat.sourceforge.io/research/cart-pole/cart-pole-equations.html">Equations of Motion for the Cart and Pole Control Task</see>.
/// </summary>
/// <typeparam name="T">The floating-point type used for parameters and state.</typeparam>
public class CartSinglePoleEquations<T>
    where T : IFloatingPointIeee754<T>
{
    readonly T g;
    readonly T m;
    readonly T m_t;
    readonly T r;
    readonly T b_p;
    readonly T b_c;

    /// <summary>
    /// Constructs the model with the parameters from Table 4.
    /// </summary>
    public CartSinglePoleEquations()
        : this(
            g: T.CreateChecked(9.8),
            m: T.CreateChecked(0.1),
            m_c: T.One,
            r: T.CreateChecked(0.5),
            b_p: T.CreateChecked(0.001),
            b_c: T.CreateChecked(0.1))
    {}

    /// <summary>
    /// Constructs the model with the supplied physical parameters.
    /// </summary>
    /// <param name="g">Magnitude of gravitational acceleration (m/s²).</param>
    /// <param name="m">Mass of the pole (kg).</param>
    /// <param name="m_c">Mass of the cart (kg).</param>
    /// <param name="r">Distance from the pivot to the pole's centre of mass (m).</param>
    /// <param name="b_p">Linear pivot damping coefficient (N m s/rad).</param>
    /// <param name="b_c">Linear cart-track damping coefficient (N s/m).</param>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="m"/>, <paramref name="m_c"/> and <paramref name="r"/> must be finite and greater than zero.
    /// </exception>
    public CartSinglePoleEquations(T g, T m, T m_c, T r, T b_p, T b_c)
    {
        ParameterValidation.CheckPositiveFinite(m, nameof(m));
        ParameterValidation.CheckPositiveFinite(m_c, nameof(m_c));
        ParameterValidation.CheckPositiveFinite(r, nameof(r));

        this.g = g;
        this.m = m;
        m_t = m + m_c;
        this.r = r;
        this.b_p = b_p;
        this.b_c = b_c;
    }

    /// <summary>
    /// Calculates the cart's horizontal acceleration and the pole's angular acceleration.
    /// </summary>
    /// <param name="state">The four values described by <see cref="CartSinglePolePhysics{T}.State"/>.</param>
    /// <param name="f">Horizontal force on the cart (N), positive to the right.</param>
    /// <param name="xa">Cart acceleration (m/s²), positive to the right.</param>
    /// <param name="thetaa">Pole angular acceleration (rad/s²), positive clockwise.</param>
    /// <exception cref="ArgumentException"><paramref name="state"/> must contain exactly four elements.</exception>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void CalcAccelerations(
        ReadOnlySpan<T> state,
        T f,
        out T xa,
        out T thetaa)
    {
        StateValidation.CheckLength(state.Length, CartSinglePolePhysics<T>.StateSize, nameof(state));

        T xv = state[1];
        T theta = state[2];
        T thetav = state[3];

        (T sin_theta, T cos_theta) = T.SinCos(theta);
        T cos_theta_sqr = cos_theta * cos_theta;
        T thetav_sqr = thetav * thetav;

        T three = T.CreateChecked(3);
        T four = T.CreateChecked(4);
        T threeQuarters = three / four;

        // Cart acceleration, equation (48).
        xa = (f + m*r*thetav_sqr*sin_theta - b_c*xv
            - threeQuarters*m*g*sin_theta*cos_theta
            + (three*b_p*thetav*cos_theta)/(four*r))
            / (m_t - threeQuarters*m*cos_theta_sqr);

        // Pole angular acceleration, equation (49).
        thetaa = (three/(four*r)) * (g*sin_theta - xa*cos_theta - (b_p*thetav)/(m*r));
    }

    internal void CalcDerivative(ReadOnlySpan<T> state, T f, Span<T> derivative)
    {
        CalcAccelerations(state, f, out T xa, out T thetaa);

        derivative[0] = state[1];
        derivative[1] = xa;
        derivative[2] = state[3];
        derivative[3] = thetaa;
    }
}
