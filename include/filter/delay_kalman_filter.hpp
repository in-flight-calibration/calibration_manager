#pragma once

#include <ifc_tools/filter/kalman_filter.hpp>

#include <cmath>
#include <cstddef>

namespace calibration_manager
{

struct DelayErrorModel
{
    double sd_ms = 0.0;
    double time_constant_s = 0.0;
};

struct DelayKalmanFilterParameters : public ifc_tools::KalmanFilterParameters
{
    double slew_rate_ms_s = 4.2;
    DelayErrorModel flow = {3.0, 1000.0};
    DelayErrorModel horizon = {6.0, 300.0};
    std::size_t max_rejections = 3;

    DelayKalmanFilterParameters()
    {
        innovation_gate = 5.0;
    }
};

enum class DelayUpdate
{
    ACCEPTED,
    REJECTED,
    RESET
};

class DelayKalmanFilter final : public ifc_tools::KalmanFilter<3>
{
public:
    static constexpr double INITIAL_SD_MS = 1000.0;

    explicit DelayKalmanFilter(const DelayKalmanFilterParameters& params)
        : KalmanFilter(params),
          _params(params)
    {
    }

    explicit DelayKalmanFilter(DelayKalmanFilterParameters&&) = delete;

    bool initialized() const
    {
        return _initialized;
    }

    DelayUpdate update_flow(double z_ms, double R_ms2, double window_s)
    {
        return update(observation(FLOW_ERROR), z_ms, R_ms2, window_s);
    }

    DelayUpdate update_horizon(double z_ms, double R_ms2, double window_s)
    {
        return update(observation(HORIZON_ERROR), z_ms, R_ms2, window_s);
    }

    double delay() const
    {
        return _x(DELAY);
    }

    double delay_sd() const
    {
        return std::sqrt(_P(DELAY, DELAY));
    }

    double flow_error() const
    {
        return _x(FLOW_ERROR);
    }

    double horizon_error() const
    {
        return _x(HORIZON_ERROR);
    }

protected:
    Covariance transition(double dt) const override
    {
        Covariance F = Covariance::Identity();
        F(FLOW_ERROR, FLOW_ERROR) = decay(_params.flow, dt);
        F(HORIZON_ERROR, HORIZON_ERROR) = decay(_params.horizon, dt);
        return F;
    }

    Covariance process_noise(double dt) const override
    {
        const double slew_sd = _params.slew_rate_ms_s / 3.0;
        Covariance Q = Covariance::Zero();
        Q(DELAY, DELAY) = slew_sd * slew_sd * dt * _window_s;
        Q(FLOW_ERROR, FLOW_ERROR) = error_noise(_params.flow, dt);
        Q(HORIZON_ERROR, HORIZON_ERROR) = error_noise(_params.horizon, dt);
        return Q;
    }

private:
    static constexpr Eigen::Index DELAY = 0;
    static constexpr Eigen::Index FLOW_ERROR = 1;
    static constexpr Eigen::Index HORIZON_ERROR = 2;

    const DelayKalmanFilterParameters& _params;

    bool _initialized = false;
    std::size_t _rejections = 0;
    double _window_s = 0.0;

    static double decay(const DelayErrorModel& error, double dt)
    {
        return std::exp(-dt / error.time_constant_s);
    }

    static double error_noise(const DelayErrorModel& error, double dt)
    {
        const double a = decay(error, dt);
        return error.sd_ms * error.sd_ms * (1.0 - a * a);
    }

    static Observation<1> observation(Eigen::Index error)
    {
        Observation<1> H = Observation<1>::Zero();
        H(0, DELAY) = 1.0;
        H(0, error) = 1.0;
        return H;
    }

    DelayUpdate update(const Observation<1>& H, double z_ms, double R_ms2, double window_s)
    {
        if (!_initialized)
        {
            reset();
        }

        _window_s = window_s;

        const Correction correction = correct(H, z_ms, R_ms2);

        if (correction == Correction::INVALID)
        {
            return DelayUpdate::REJECTED;
        }

        if (correction == Correction::REJECTED)
        {
            if (++_rejections < _params.max_rejections)
            {
                return DelayUpdate::REJECTED;
            }

            reset();
            correct(H, z_ms, R_ms2);
            return DelayUpdate::RESET;
        }

        _rejections = 0;
        return DelayUpdate::ACCEPTED;
    }

    void reset()
    {
        Covariance P = Covariance::Zero();
        P(DELAY, DELAY) = INITIAL_SD_MS * INITIAL_SD_MS;
        P(FLOW_ERROR, FLOW_ERROR) = _params.flow.sd_ms * _params.flow.sd_ms;
        P(HORIZON_ERROR, HORIZON_ERROR) = _params.horizon.sd_ms * _params.horizon.sd_ms;
        initialize(State::Zero(), P);
        _rejections = 0;
        _initialized = true;
    }

    Correction correct(const Observation<1>& H, double z_ms, double R_ms2)
    {
        return KalmanFilter::correct<1>(Measurement<1>::Constant(z_ms), H, MeasurementCovariance<1>::Constant(R_ms2));
    }
};

}
