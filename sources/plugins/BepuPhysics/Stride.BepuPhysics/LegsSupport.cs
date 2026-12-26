// Copyright (c) .NET Foundation and Contributors (https://dotnetfoundation.org/ & https://stride3d.net)
// Distributed under the MIT license. See the LICENSE.md file in the project root for more information.

using System.Numerics;

namespace Stride.BepuPhysics;

/// <summary>
/// What a <see cref="BodyOnLegsComponent"/> stands on during one simulation step, as the game probed it.
/// </summary>
/// <param name="Collidable">The static or the body under the legs</param>
/// <param name="Point">World space point of the support where the forces act</param>
/// <param name="Normal">World space normal of the support, of length one</param>
/// <param name="HeightError">How far the body is below the height it should have over the support, along <paramref name="Normal"/>; negative when it is above</param>
/// <param name="Kind">What the legs do on this support</param>
public readonly record struct LegsSupport(CollidableComponent Collidable, Vector3 Point, Vector3 Normal, float HeightError, LegsSupportKind Kind = LegsSupportKind.Stand);

/// <summary>
/// What the legs of a <see cref="BodyOnLegsComponent"/> do on a <see cref="LegsSupport"/>.
/// </summary>
public enum LegsSupportKind
{
    /// <summary> The spring pushes the body up to its height and pulls it down to it, the traction drives its velocity </summary>
    Stand,

    /// <summary> As <see cref="Stand"/> without the pull down: the body is free to leave the support upward, as in a jump </summary>
    PushOnly,

    /// <summary> No spring, the support is too steep to stand on: the legs only hold on to it, with <see cref="BodyOnLegsComponent.MaximumHoldForce"/> </summary>
    Hold,
}
