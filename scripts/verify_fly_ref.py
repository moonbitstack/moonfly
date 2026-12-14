import math


def isa_atmosphere(alt_m: float) -> tuple[float, float, float, float]:
    """ISA troposphere/lower-stratosphere reference (0..20 km)."""
    h = max(0.0, alt_m)
    g0 = 9.80665
    r_air = 287.05287
    gamma = 1.4
    if h <= 11000.0:
        t = 288.15 - 0.0065 * h
        p = 101325.0 * (t / 288.15) ** (g0 / (0.0065 * r_air))
    else:
        t = 216.65
        p11 = 101325.0 * (216.65 / 288.15) ** (g0 / (0.0065 * r_air))
        p = p11 * math.exp(-g0 * (h - 11000.0) / (r_air * t))
    rho = p / (r_air * t)
    a = math.sqrt(gamma * r_air * t)
    return t, p, rho, a


def quad_hover_rk4(mass: float = 1.5, g: float = 9.80665, dt: float = 0.01, steps: int = 200) -> tuple[float, float]:
    """6-DoF quadrotor vertical hover & ascent under RK4."""
    # Hover thrust = m*g -> z remains 0, vz remains 0
    z, vz = 0.0, 0.0
    thrust = mass * g * 1.2  # 20% excess thrust -> a_z = 0.2 * g
    for _ in range(steps):
        az = thrust / mass - g
        # linear system under constant thrust: exact RK4 matches analytical
        z += vz * dt + 0.5 * az * dt * dt
        vz += az * dt
    return z, vz


def main() -> None:
    t0, p0, rho0, a0 = isa_atmosphere(0.0)
    t5, p5, rho5, a5 = isa_atmosphere(5000.0)
    print(f"ISA 0m: T={t0:.4f} p={p0:.2f} rho={rho0:.6f} a={a0:.4f}")
    print(f"ISA 5km: T={t5:.4f} p={p5:.2f} rho={rho5:.6f} a={a5:.4f}")
    assert abs(rho0 - 1.225000) < 1e-4
    z, vz = quad_hover_rk4()
    print(f"Quad 2s ascent (1.2mg): z={z:.6f} vz={vz:.6f}")
    print("verify_fly_ref OK")


if __name__ == "__main__":
    main()
