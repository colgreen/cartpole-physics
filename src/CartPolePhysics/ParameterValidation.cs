using System;
using System.Numerics;

namespace CartPolePhysics;

internal static class ParameterValidation
{
    public static void CheckPositiveFinite<T>(T value, string paramName)
        where T : IFloatingPointIeee754<T>
    {
        if(!T.IsFinite(value) || value <= T.Zero)
            throw new ArgumentOutOfRangeException(paramName, value, "Value must be finite and greater than zero.");
    }
}
