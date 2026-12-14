//! Fossen 3-DOF vessel model. One crate, two consumers: the estimator's
//! process model and the simulator's plant (D-020). Same coefficients, same
//! code, run backward and forward.
//!
//! State split follows the contract: eta = [n, e, psi] in the local NED
//! tangent frame (meters, radians), nu = [u, v, r] in the `BodyVelocity`
//! order (surge, sway, yaw rate). Kinematics eta_dot = R(psi) nu, dynamics
//! M nu_dot + C(nu) nu + D(u) nu = tau with tau the contract `ForceDemand`.
//!
//! The terms, SNAME convention, body origin midship (D-042):
//! - M is rigid-body plus added mass, with the sway-yaw block coupled through
//!   m x_g less the mean of Y_rdot and N_vdot. An ideal fluid makes the two
//!   equal; a regression such as Clarke's does not, and the difference is
//!   its scatter. Symmetric, M makes the kinetic energy 1/2 nu^T M nu, which
//!   C and D_0 can only keep or lower. Surge is uncoupled.
//! - C(nu) comes from the full momenta p = M nu, as Fossen's MSS `m2c` does
//!   in 3-DOF. It carries the Munk moment and is skew-symmetric, so
//!   workless.
//! - D(u) = D_0 + max(u, 0) D_1. D_0 is diagonal, the damping at rest. D_1 is
//!   the sway-yaw lift that grows with speed ahead; astern it is left out
//!   (D-042). D_1 need not be symmetric, so D can feed energy in: that is
//!   how a hull loses its straight-line stability.

#![no_std]

mod frame;

pub use frame::LocalFrame;

use core::f64::consts::PI;

use coxswain_contract::{ForceDemand, Fossen3DofParams};
use nalgebra::{Matrix3, RowVector3, Vector3};

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum ModelError {
    /// M is not positive definite: a non-positive diagonal, or a sway-yaw
    /// coupling at least as large as the inertias it couples.
    NonPositiveInertia,
    /// A coefficient that must damp does not, or one is not finite: D_0's
    /// diagonal must be negative and Y_uv at most zero. Guidance divides by
    /// the sway damping these make up.
    NotDamping,
}

pub struct Fossen3Dof {
    m: Matrix3<f64>,
    m_inv: Matrix3<f64>,
    d0: Matrix3<f64>,
    d1: Matrix3<f64>,
}

impl Fossen3Dof {
    pub fn new(params: &Fossen3DofParams) -> Result<Self, ModelError> {
        let p = params;
        let m_u = p.mass_kg - p.x_udot;
        let m_v = p.mass_kg - p.y_vdot;
        let m_r = p.izz_kg_m2 - p.n_rdot;
        let m_c = p.mass_kg * p.x_g_m - 0.5 * (p.y_rdot + p.n_vdot);
        let det_vr = m_v * m_r - m_c * m_c;
        // The negated comparisons also reject NaN parameters.
        if !(m_u > 0.0 && m_v > 0.0 && det_vr > 0.0) {
            return Err(ModelError::NonPositiveInertia);
        }
        let lift = [p.y_ur, p.n_uv, p.n_ur];
        if !(p.x_u < 0.0 && p.y_v < 0.0 && p.n_r < 0.0 && p.y_uv <= 0.0)
            || !lift.iter().all(|c| c.is_finite())
        {
            return Err(ModelError::NotDamping);
        }
        #[rustfmt::skip]
        let m_inv = Matrix3::new(
            1.0 / m_u, 0.0,            0.0,
            0.0,       m_r / det_vr,   -m_c / det_vr,
            0.0,       -m_c / det_vr,  m_v / det_vr,
        );
        #[rustfmt::skip]
        let m = Matrix3::new(
            m_u, 0.0, 0.0,
            0.0, m_v, m_c,
            0.0, m_c, m_r,
        );
        #[rustfmt::skip]
        let d1 = Matrix3::new(
            0.0, 0.0,    0.0,
            0.0, -p.y_uv, -p.y_ur,
            0.0, -p.n_uv, -p.n_ur,
        );
        Ok(Self {
            m,
            m_inv,
            d0: Matrix3::from_diagonal(&Vector3::new(-p.x_u, -p.y_v, -p.n_r)),
            d1,
        })
    }

    /// D(u): the lift block grows with speed ahead only.
    fn damping(&self, u: f64) -> Matrix3<f64> {
        self.d0 + self.d1 * u.max(0.0)
    }

    /// Body-frame acceleration nu_dot = M^-1 (tau - C(nu) nu - D(u) nu).
    pub fn nu_dot(&self, nu: Vector3<f64>, tau: &ForceDemand) -> Vector3<f64> {
        let tau = Vector3::new(tau.surge_n, tau.sway_n, tau.yaw_nm);
        self.m_inv * (tau - self.coriolis(nu) * nu - self.damping(nu[0]) * nu)
    }

    /// d(nu_dot)/d(nu), analytic; the estimator's EKF consumes it. At u = 0
    /// it takes the one-sided derivative from astern, where D_1 is off.
    pub fn jacobian_nu(&self, nu: Vector3<f64>) -> Matrix3<f64> {
        let (u, v, r) = (nu[0], nu[1], nu[2]);
        let s = &self.m;
        let p = s * nu;
        // C(nu) nu = [-p_v r, p_u r, p_v u - p_u v] with p = S nu.
        let row = |i: usize| RowVector3::new(s[(i, 0)], s[(i, 1)], s[(i, 2)]);
        let c_jac = Matrix3::from_rows(&[
            -row(1) * r + RowVector3::new(0.0, 0.0, -p[1]),
            row(0) * r + RowVector3::new(0.0, 0.0, p[0]),
            row(1) * u - row(0) * v + RowVector3::new(p[1], -p[0], 0.0),
        ]);
        let mut d_jac = self.damping(u);
        if u > 0.0 {
            // d(max(u, 0) D_1 nu)/du lands in the surge column.
            let lift = self.d1 * nu;
            for i in 0..3 {
                d_jac[(i, 0)] += lift[i];
            }
        }
        -(self.m_inv * (c_jac + d_jac))
    }

    /// Rotation of body velocities into the NED tangent frame: z-rotation by
    /// psi acting on (n, e), passthrough for r.
    pub fn rotation(psi: f64) -> Matrix3<f64> {
        let (s, c) = (libm::sin(psi), libm::cos(psi));
        #[rustfmt::skip]
        let r = Matrix3::new(
            c,   -s,  0.0,
            s,   c,   0.0,
            0.0, 0.0, 1.0,
        );
        r
    }

    /// One RK4 step of the full state (eta, nu) under constant tau over dt.
    /// psi is wrapped to (-pi, pi] after the step.
    pub fn step(
        &self,
        eta: Vector3<f64>,
        nu: Vector3<f64>,
        tau: &ForceDemand,
        dt_s: f64,
    ) -> (Vector3<f64>, Vector3<f64>) {
        let f = |eta: Vector3<f64>, nu: Vector3<f64>| {
            (Self::rotation(eta[2]) * nu, self.nu_dot(nu, tau))
        };
        let h = dt_s;
        let (k1e, k1n) = f(eta, nu);
        let (k2e, k2n) = f(eta + 0.5 * h * k1e, nu + 0.5 * h * k1n);
        let (k3e, k3n) = f(eta + 0.5 * h * k2e, nu + 0.5 * h * k2n);
        let (k4e, k4n) = f(eta + h * k3e, nu + h * k3n);
        let mut eta_next = eta + (h / 6.0) * (k1e + 2.0 * k2e + 2.0 * k3e + k4e);
        let nu_next = nu + (h / 6.0) * (k1n + 2.0 * k2n + 2.0 * k3n + k4n);
        eta_next[2] = wrap_pi(eta_next[2]);
        (eta_next, nu_next)
    }

    /// C(nu) from the momenta of M. Skew-symmetric by construction, so the
    /// Coriolis term is workless; the tests assert it.
    fn coriolis(&self, nu: Vector3<f64>) -> Matrix3<f64> {
        let p = self.m * nu;
        #[rustfmt::skip]
        let c = Matrix3::new(
            0.0,  0.0,   -p[1],
            0.0,  0.0,   p[0],
            p[1], -p[0], 0.0,
        );
        c
    }
}

/// Wrap an angle to (-pi, pi].
fn wrap_pi(psi: f64) -> f64 {
    let two_pi = 2.0 * PI;
    let mut w = psi % two_pi;
    if w > PI {
        w -= two_pi;
    } else if w <= -PI {
        w += two_pi;
    }
    w
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Example vessel params from docs/manifest-schema.md.
    fn example() -> Fossen3DofParams {
        Fossen3DofParams {
            mass_kg: 210.0,
            izz_kg_m2: 118.1,
            x_udot: -18.0,
            y_vdot: -72.8,
            n_rdot: -2.9,
            x_u: -35.0,
            y_v: -46.1,
            n_r: -19.5,
            x_g_m: 0.0,
            y_rdot: -18.5,
            n_vdot: -36.5,
            y_uv: -80.2,
            y_ur: 46.3,
            n_uv: -12.6,
            n_ur: -82.7,
        }
    }

    /// Diagonal M and D, no lift: the model before D-042, whose axes
    /// decouple at rest.
    fn diagonal() -> Fossen3DofParams {
        Fossen3DofParams {
            mass_kg: 210.0,
            izz_kg_m2: 95.0,
            x_udot: -18.0,
            y_vdot: -140.0,
            n_rdot: -80.0,
            x_u: -35.0,
            y_v: -220.0,
            n_r: -110.0,
            ..Default::default()
        }
    }

    fn model() -> Fossen3Dof {
        Fossen3Dof::new(&example()).unwrap()
    }

    fn kinetic(m: &Fossen3Dof, nu: Vector3<f64>) -> f64 {
        0.5 * nu.dot(&(m.m * nu))
    }

    fn tau(surge: f64, sway: f64, yaw: f64) -> ForceDemand {
        ForceDemand {
            surge_n: surge,
            sway_n: sway,
            yaw_nm: yaw,
        }
    }

    fn zero() -> Vector3<f64> {
        Vector3::zeros()
    }

    /// Integrate for `steps` steps of `dt`, returning the final state.
    fn integrate(
        m: &Fossen3Dof,
        mut eta: Vector3<f64>,
        mut nu: Vector3<f64>,
        tau: &ForceDemand,
        dt: f64,
        steps: usize,
    ) -> (Vector3<f64>, Vector3<f64>) {
        for _ in 0..steps {
            (eta, nu) = m.step(eta, nu, tau, dt);
        }
        (eta, nu)
    }

    /// Decoupled first-order response: constant force in one axis from rest
    /// converges to force/damping with time constant inertia/damping, and the
    /// approach matches the analytic exponential.
    fn assert_terminal(axis: usize, force: f64, inertia: f64, damping: f64) {
        let m = Fossen3Dof::new(&diagonal()).unwrap();
        let t = match axis {
            0 => tau(force, 0.0, 0.0),
            1 => tau(0.0, force, 0.0),
            _ => tau(0.0, 0.0, force),
        };
        let v_inf = force / damping;
        let tc = inertia / damping;
        let dt = 0.01;
        let mut eta = zero();
        let mut nu = zero();
        let steps = libm::round(8.0 * tc / dt) as usize;
        for i in 1..=steps {
            (eta, nu) = m.step(eta, nu, &t, dt);
            // Sample the approach at ~1, 2, 4 time constants.
            let time = i as f64 * dt;
            for k in [1.0, 2.0, 4.0] {
                if (time - k * tc).abs() < 0.5 * dt {
                    let analytic = v_inf * (1.0 - libm::exp(-time / tc));
                    assert!(
                        ((nu[axis] - analytic) / analytic).abs() < 1e-3,
                        "axis {axis} at t={time}: sim {} vs analytic {analytic}",
                        nu[axis]
                    );
                }
            }
        }
        assert!(
            ((nu[axis] - v_inf) / v_inf).abs() < 1e-3,
            "axis {axis} terminal: {} vs {v_inf}",
            nu[axis]
        );
    }

    #[test]
    fn terminal_surge() {
        assert_terminal(0, 70.0, 210.0 + 18.0, 35.0);
    }

    #[test]
    fn terminal_sway() {
        assert_terminal(1, 110.0, 210.0 + 140.0, 220.0);
    }

    #[test]
    fn terminal_yaw() {
        assert_terminal(2, 55.0, 95.0 + 80.0, 110.0);
    }

    #[test]
    fn coriolis_is_workless() {
        let m = model();
        let cases = [
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            Vector3::new(0.0, 0.0, 1.0),
            Vector3::new(2.0, -0.5, 0.3),
            Vector3::new(-1.3, 0.7, -0.9),
        ];
        for nu in cases {
            let power = nu.dot(&(m.coriolis(nu) * nu));
            assert!(power.abs() < 1e-12, "nu^T C nu = {power} for {nu:?}");
        }
    }

    /// Holds for D_0 alone, by construction: M is symmetric, C is workless
    /// and D_0 damps. Shown on the example with its damping a thousandth of
    /// itself, where a non-symmetric M fed energy in. The lift block D_1
    /// need not be dissipative: a hull that loses its straight-line stability
    /// gains energy from its own motion, which
    /// `example_hull_turns_unstable_with_speed` shows.
    #[test]
    fn passivity_energy_decreases_unforced() {
        let e = example();
        let lightly = Fossen3DofParams {
            x_u: e.x_u * 1e-3,
            y_v: e.y_v * 1e-3,
            n_r: e.n_r * 1e-3,
            ..e
        };
        // Coupled the other way round too, which a non-symmetric M allowed.
        let opposed = Fossen3DofParams {
            y_rdot: -150.0,
            n_vdot: 150.0,
            ..e
        };
        for p in [e, lightly, opposed] {
            let p = Fossen3DofParams {
                y_uv: 0.0,
                y_ur: 0.0,
                n_uv: 0.0,
                n_ur: 0.0,
                ..p
            };
            let m = Fossen3Dof::new(&p).unwrap();
            let t = tau(0.0, 0.0, 0.0);
            for nu0 in [
                Vector3::new(1.0, 0.5, 0.3),
                Vector3::new(-0.5, 1.0, -0.8),
                Vector3::new(2.0, -0.3, 0.6),
            ] {
                let (mut eta, mut nu) = (zero(), nu0);
                let mut energy = kinetic(&m, nu);
                for _ in 0..6000 {
                    (eta, nu) = m.step(eta, nu, &t, 0.01);
                    let next = kinetic(&m, nu);
                    assert!(next <= energy, "energy rose: {next} > {energy}, {p:?}");
                    energy = next;
                }
            }
        }
    }

    #[test]
    fn jacobian_matches_finite_difference() {
        let m = model();
        let t = tau(50.0, -20.0, 10.0);
        let cases = [
            Vector3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(1.5, -0.4, 0.2),
            Vector3::new(-0.8, 0.6, -0.5),
            Vector3::new(3.0, 0.3, -0.4),
        ];
        let eps = 1e-5;
        for nu in cases {
            let jac = m.jacobian_nu(nu);
            for j in 0..3 {
                let mut hi = nu;
                let mut lo = nu;
                hi[j] += eps;
                lo[j] -= eps;
                let col = (m.nu_dot(hi, &t) - m.nu_dot(lo, &t)) / (2.0 * eps);
                for i in 0..3 {
                    assert!(
                        (jac[(i, j)] - col[i]).abs() < 1e-6,
                        "J[{i},{j}] = {} vs fd {} at {nu:?}",
                        jac[(i, j)],
                        col[i]
                    );
                }
            }
        }
    }

    #[test]
    fn rk4_error_scales_fourth_order() {
        let m = model();
        let t = tau(200.0, 100.0, 50.0);
        let eta0 = zero();
        let nu0 = Vector3::new(2.0, 1.0, 0.5);
        let t_end = 2.0;
        let run = |dt: f64| {
            let steps = libm::round(t_end / dt) as usize;
            integrate(&m, eta0, nu0, &t, dt, steps)
        };
        let (eta_ref, nu_ref) = run(1e-3);
        let err = |dt: f64| {
            let (eta, nu) = run(dt);
            libm::sqrt((eta - eta_ref).norm_squared() + (nu - nu_ref).norm_squared())
        };
        let ratio = err(0.2) / err(0.1);
        assert!(
            (8.0..=32.0).contains(&ratio),
            "error ratio {ratio} outside [8, 32]"
        );
    }

    #[test]
    fn straight_line_moves_north() {
        let m = model();
        // tau = D nu exactly balances damping; Coriolis vanishes for pure
        // surge, so the state is a fixed point of the dynamics.
        let t = tau(35.0, 0.0, 0.0);
        let nu0 = Vector3::new(1.0, 0.0, 0.0);
        let (eta, nu) = integrate(&m, zero(), nu0, &t, 0.1, 100);
        assert!((eta[0] - 10.0).abs() < 1e-9, "north {}", eta[0]);
        assert!(eta[1].abs() < 1e-9, "east {}", eta[1]);
        assert!(eta[2].abs() < 1e-12, "psi {}", eta[2]);
        assert!((nu - nu0).norm() < 1e-12, "nu drifted: {nu:?}");
    }

    #[test]
    fn heading_east_pure_surge_moves_east() {
        let m = model();
        let t = tau(35.0, 0.0, 0.0);
        let eta0 = Vector3::new(0.0, 0.0, PI / 2.0);
        let nu0 = Vector3::new(1.0, 0.0, 0.0);
        let (eta, _) = integrate(&m, eta0, nu0, &t, 0.1, 10);
        assert!((eta[1] - 1.0).abs() < 1e-9, "east {}", eta[1]);
        assert!(eta[0].abs() < 1e-9, "north {}", eta[0]);
    }

    /// Before D-042 the model was these formulas, with diagonal M and D;
    /// with the new terms at zero it still is.
    #[test]
    fn without_the_new_terms_the_model_is_unchanged() {
        let p = diagonal();
        let m = Fossen3Dof::new(&p).unwrap();
        let (m_u, m_v, m_r) = (228.0, 350.0, 175.0);
        let t = tau(50.0, -20.0, 10.0);
        for nu in [Vector3::new(1.5, -0.4, 0.2), Vector3::new(-0.8, 0.6, -0.5)] {
            let (u, v, r) = (nu[0], nu[1], nu[2]);
            let old = Vector3::new(
                (50.0 + m_v * v * r - 35.0 * u) / m_u,
                (-20.0 - m_u * u * r - 220.0 * v) / m_v,
                (10.0 - (m_v - m_u) * u * v - 110.0 * r) / m_r,
            );
            assert!((m.nu_dot(nu, &t) - old).norm() < 1e-12, "{nu:?}");
        }
    }

    /// The sway-yaw block of the Jacobian on a straight run at speed u.
    fn straight_run_eigen_max(m: &Fossen3Dof, u: f64) -> f64 {
        let j = m.jacobian_nu(Vector3::new(u, 0.0, 0.0));
        let (a, b, c, d) = (j[(1, 1)], j[(1, 2)], j[(2, 1)], j[(2, 2)]);
        let half_tr = 0.5 * (a + d);
        let disc = half_tr * half_tr - (a * d - b * c);
        if disc >= 0.0 {
            half_tr + libm::sqrt(disc)
        } else {
            half_tr
        }
    }

    /// The example hull (diary 2026-12-12): stable on a straight course to
    /// about 2 m/s, unstable from 2.5 m/s. The scratch analysis that chose
    /// the coefficients put the crossing between the two.
    #[test]
    fn example_hull_turns_unstable_with_speed() {
        let m = model();
        for u in [0.5, 1.0, 2.0] {
            let e = straight_run_eigen_max(&m, u);
            assert!(e < 0.0, "u {u}: {e}");
        }
        for u in [2.5, 3.0, 5.0] {
            let e = straight_run_eigen_max(&m, u);
            assert!(e > 0.0, "u {u}: {e}");
        }
        // Astern the lift is off, so only damping at rest and the Munk
        // moment are left; the Munk moment wins sooner.
        let e = straight_run_eigen_max(&m, -1.0);
        assert!(e > 0.0, "astern at 1 m/s: {e}");
    }

    #[test]
    fn coefficients_that_do_not_damp_rejected() {
        let e = example();
        for p in [
            Fossen3DofParams { x_u: 0.0, ..e },
            Fossen3DofParams { y_v: 5.0, ..e },
            Fossen3DofParams { n_r: f64::NAN, ..e },
            Fossen3DofParams { y_uv: 10.0, ..e },
            Fossen3DofParams {
                n_ur: f64::INFINITY,
                ..e
            },
        ] {
            assert!(
                matches!(Fossen3Dof::new(&p), Err(ModelError::NotDamping)),
                "{p:?}"
            );
        }
    }

    #[test]
    fn non_positive_inertia_rejected() {
        let mut p = example();
        p.mass_kg = -300.0;
        assert!(matches!(
            Fossen3Dof::new(&p),
            Err(ModelError::NonPositiveInertia)
        ));
        // A coupling as large as the inertias it couples.
        let p = Fossen3DofParams {
            y_rdot: -400.0,
            n_vdot: -400.0,
            ..example()
        };
        assert!(matches!(
            Fossen3Dof::new(&p),
            Err(ModelError::NonPositiveInertia)
        ));
    }

    #[test]
    fn psi_wraps_into_half_open_interval() {
        assert!((wrap_pi(3.0 * PI) - PI).abs() < 1e-12);
        assert!((wrap_pi(-PI) - PI).abs() < 1e-12);
        assert!((wrap_pi(PI + 0.1) - (-PI + 0.1)).abs() < 1e-12);
    }
}
