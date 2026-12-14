namespace PicoSteamVrBridge.Math3D;

/// <summary>
/// Quaternion / vector math with EXACT conventions matching SlimeVR's
/// io.github.axisangles.ktmath library (verified against its source):
///
///   - Quaternions are (W, X, Y, Z), Hamilton convention, rotate via q*v*q^-1.
///   - Euler YXZ extraction mirrors ktmath's Matrix3.toEulerAngles(YXZ):
///       X = asin(-m12), Y = atan2(m02, m22), Z = atan2(m10, m11)
///     (row-major m[row, col]; gimbal fallback uses Z=0).
///   - SlimeVR's receive path mirrors quaternions as (W,-X,-Y,Z) — this is the
///     left-handed (VRChat/Unity) to right-handed conversion it applies to every
///     incoming rotation — and post-multiplies by a constant 180° yaw.
/// </summary>
public readonly record struct Quat(float W, float X, float Y, float Z)
{
    public static readonly Quat Identity = new(1f, 0f, 0f, 0f);

    /// <summary>SlimeVR's LH→RH mirror: (W,-X,-Y,Z). An involution.</summary>
    public Quat Mirror() => new(W, -X, -Y, Z);

    /// <summary>180° rotation about Y — SlimeVR's constant postReceivingOffset.</summary>
    public static readonly Quat Yaw180 = new(0f, 0f, 1f, 0f);

    public static Quat operator *(Quat a, Quat b) => new(
        a.W * b.W - a.X * b.X - a.Y * b.Y - a.Z * b.Z,
        a.W * b.X + a.X * b.W + a.Y * b.Z - a.Z * b.Y,
        a.W * b.Y - a.X * b.Z + a.Y * b.W + a.Z * b.X,
        a.W * b.Z + a.X * b.Y - a.Y * b.X + a.Z * b.W);

    public Quat Conjugate() => new(W, -X, -Y, -Z);

    public Quat Normalized()
    {
        var len = MathF.Sqrt(W * W + X * X + Y * Y + Z * Z);
        return len < 1e-12f ? Identity : new Quat(W / len, X / len, Y / len, Z / len);
    }

    /// <summary>Rotation about the +Y axis by <paramref name="radians"/>.</summary>
    public static Quat Yaw(float radians) =>
        new(MathF.Cos(radians / 2f), 0f, MathF.Sin(radians / 2f), 0f);

    /// <summary>Full YXZ euler (pitch=X, yaw=Y, roll=Z) to quaternion — matches ktmath's YXZ formula.</summary>
    public static Quat FromEulerYxz(float x, float y, float z)
    {
        float cX = MathF.Cos(x / 2f), cY = MathF.Cos(y / 2f), cZ = MathF.Cos(z / 2f);
        float sX = MathF.Sin(x / 2f), sY = MathF.Sin(y / 2f), sZ = MathF.Sin(z / 2f);
        return new Quat(
            cX * cY * cZ + sX * sY * sZ,
            cY * cZ * sX + cX * sY * sZ,
            cX * cZ * sY - cY * sX * sZ,
            cX * cY * sZ - cZ * sX * sY);
    }

    /// <summary>
    /// Decomposes to YXZ euler angles (radians) using ktmath's exact formulas
    /// (Matrix3.toEulerAnglesAssumingOrthonormal(YXZ)) so that rebuilding the
    /// quaternion from the result reproduces the input rotation for any pose,
    /// including |pitch| &gt; 90°.
    /// </summary>
    public (float X, float Y, float Z) ToEulerYxz()
    {
        var q = Normalized();
        float m00 = 1f - 2f * (q.Y * q.Y + q.Z * q.Z);
        float m01 = 2f * (q.X * q.Y - q.W * q.Z);
        float m02 = 2f * (q.X * q.Z + q.W * q.Y);
        float m12 = 2f * (q.Y * q.Z - q.W * q.X);
        float m20 = 2f * (q.X * q.Z - q.W * q.Y);
        float m21 = 2f * (q.W * q.X + q.Y * q.Z);
        float m22 = 1f - 2f * (q.X * q.X + q.Y * q.Y);

        // ktmath: kc = zx*zx + zz*zz where zx = m02, zz = m22.
        float kc = m02 * m02 + m22 * m22;
        if (kc <= 1e-12f)
        {
            // Gimbal lock (pitch = ±90°): fold roll into yaw, Z = 0.
            float eta = m12 <= 0f ? MathF.PI / 2f : -MathF.PI / 2f;
            return (eta, MathF.Atan2(-m20, m00), 0f);
        }

        float x = MathF.Atan2(-m12, MathF.Sqrt(kc));
        float y = MathF.Atan2(m02, m22);
        float z = MathF.Atan2(m21 * m02 - m01 * m22, m00 * m22 - m20 * m02);
        return (x, y, z);
    }

    /// <summary>Y-axis yaw of this rotation (YXZ yaw), radians.</summary>
    public float Yaw()
    {
        var q = Normalized();
        float m02 = 2f * (q.X * q.Z + q.W * q.Y);
        float m22 = 1f - 2f * (q.X * q.X + q.Y * q.Y);
        return MathF.Atan2(m02, m22);
    }
}

public readonly record struct Vec3(float X, float Y, float Z)
{
    public static Vec3 operator +(Vec3 a, Vec3 b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
    public static Vec3 operator -(Vec3 a, Vec3 b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

    /// <summary>Rotates this vector by q (v' = q*v*q^-1).</summary>
    public Vec3 Rotate(Quat q)
    {
        var v = new Quat(0f, X, Y, Z);
        var r = q * v * q.Conjugate();
        return new Vec3(r.X, r.Y, r.Z);
    }

    public float Length() => MathF.Sqrt(X * X + Y * Y + Z * Z);
}
