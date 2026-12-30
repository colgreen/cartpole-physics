using System;

namespace CartPolePhysics;

internal static class StateValidation
{
    public static void CheckLength(int length, int expected, string paramName)
    {
        if(length != expected)
            ThrowInvalidLength(expected, paramName);
    }

    // Keep exception construction out of each inlined Runge-Kutta stage.
    static void ThrowInvalidLength(int expected, string paramName)
    {
        throw new ArgumentException($"The state must contain exactly {expected} elements.", paramName);
    }
}
