import numpy as np

from perception.state_estimator import CoMEKF, EKFConfig


def test_ekf_constant_velocity_prediction():
    ekf = CoMEKF(EKFConfig(dt=0.2))
    ekf.reset([1.0, 2.0], [0.5, -0.25])
    ekf.predict()
    pos, vel = ekf.get_state()
    np.testing.assert_allclose(pos, [1.1, 1.95])
    np.testing.assert_allclose(vel, [0.5, -0.25])


def test_ekf_state_copy_does_not_mutate_filter():
    ekf = CoMEKF()
    pos, vel = ekf.get_state()
    pos[:] = 100
    vel[:] = 100
    np.testing.assert_array_equal(ekf.x, [0, 0, 0, 0])
