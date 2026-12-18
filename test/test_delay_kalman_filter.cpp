#include <filter/delay_kalman_filter.hpp>

#include <cmath>
#include <cstdio>

namespace
{

using calibration_manager::DelayKalmanFilter;
using calibration_manager::DelayKalmanFilterParameters;
using calibration_manager::DelayUpdate;

bool check(bool condition, const char* name)
{
    std::printf("%s: %s\n", condition ? "PASS" : "FAIL", name);
    return condition;
}

constexpr double WINDOW_S = 10.0;

bool near(double value, double expected, double tolerance)
{
    return std::abs(value - expected) < tolerance;
}

DelayKalmanFilterParameters parameters()
{
    DelayKalmanFilterParameters params;
    params.slew_rate_ms_s = 0.0;
    params.flow = {3.0, 1e9};
    params.horizon = {6.0, 1e9};
    params.innovation_gate = 5.0;
    params.max_rejections = 3;
    return params;
}

}

int main()
{
    bool ok = true;
    const DelayKalmanFilterParameters params = parameters();

    DelayKalmanFilter filter(params);
    ok &= check(!filter.initialized(), "starts uninitialized");
    ok &= check(filter.update_flow(-40.0, 1.0, WINDOW_S) == DelayUpdate::ACCEPTED, "accepts the first measurement");
    ok &= check(filter.initialized() && near(filter.delay(), -40.0, 1e-3), "first measurement sets the delay");
    ok &= check(near(filter.delay_sd(), std::sqrt(9.0 + 1.0), 1e-3), "first delay sd combines the measurement and the flow error sd");

    DelayKalmanFilter agree(params);

    for (int i = 0; i < 2000; ++i)
    {
        agree.update_flow(-40.0, 0.01, WINDOW_S);
        agree.update_horizon(-40.0, 0.01, WINDOW_S);
    }

    ok &= check(near(agree.delay(), -40.0, 1e-3), "agreeing methods give their common delay");
    ok &= check(near(agree.delay_sd(), 1.0 / std::sqrt(1.0 / 9.0 + 1.0 / 36.0), 0.01), "delay sd is limited by both error sds");

    DelayKalmanFilter disagree(params);

    for (int i = 0; i < 2000; ++i)
    {
        disagree.update_flow(10.0, 0.01, WINDOW_S);
        disagree.update_horizon(20.0, 0.01, WINDOW_S);
    }

    ok &= check(near(disagree.delay(), 12.0, 0.01), "disagreeing methods are weighted by their error variances");
    ok &= check(near(disagree.flow_error(), -2.0, 0.01) && near(disagree.horizon_error(), 8.0, 0.01),
        "the disagreement goes into the error states");

    const double before = agree.delay();
    ok &= check(agree.update_flow(100.0, 0.01, WINDOW_S) == DelayUpdate::REJECTED, "rejects an outlier");
    ok &= check(agree.delay() == before, "a rejected measurement leaves the state unchanged");
    ok &= check(agree.update_flow(100.0, 0.01, WINDOW_S) == DelayUpdate::REJECTED, "second consecutive rejection");
    ok &= check(agree.update_horizon(-40.0, 0.01, WINDOW_S) == DelayUpdate::ACCEPTED, "the other method still agrees");
    ok &= check(agree.update_flow(100.0, 0.01, WINDOW_S) == DelayUpdate::REJECTED, "an accepted measurement of either method clears the rejections");
    ok &= check(agree.update_horizon(100.0, 0.01, WINDOW_S) == DelayUpdate::REJECTED, "rejections of both methods are counted together");
    ok &= check(agree.update_flow(100.0, 0.01, WINDOW_S) == DelayUpdate::RESET, "resets after max_rejections consecutive rejections");
    ok &= check(near(agree.delay(), 100.0, 0.01) && agree.delay_sd() > 3.0, "reset restarts from the measurement");

    DelayKalmanFilterParameters decaying = parameters();
    decaying.slew_rate_ms_s = 6.0;
    decaying.flow = {3.0, 10.0};
    decaying.horizon = {6.0, 10.0};
    DelayKalmanFilter predicted(decaying);
    predicted.update_flow(10.0, 0.01, WINDOW_S);
    predicted.update_horizon(20.0, 0.01, WINDOW_S);
    const double error = predicted.horizon_error();
    const double sd = predicted.delay_sd();
    predicted.predict(10.0);
    ok &= check(near(predicted.horizon_error(), error * std::exp(-1.0), 1e-9), "error states decay with their time constant");
    ok &= check(near(predicted.delay_sd(), std::sqrt(sd * sd + 4.0 * 10.0 * WINDOW_S), 1e-9), "prediction adds (slew_rate / 3)² · dt · window to the delay variance");
    predicted.predict(-1.0);
    ok &= check(predicted.delay_sd() > sd, "a negative step does not change the state");

    return ok ? 0 : 1;
}
