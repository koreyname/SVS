#include "LoopCoverageGate.h"

#include <iostream>
#include <limits>

namespace {
int checks = 0;
int failures = 0;

void Expect(bool result, bool expected, const char* name)
{
    ++checks;
    if(result != expected)
    {
        std::cerr << "FAIL: " << name << std::endl;
        ++failures;
    }
}

SVS::LoopCoverageGate Window(float cover, float reject = 0.02f,
                             float noKL = 0.20f, float loose = 0.15f)
{
    return SVS::MakeLoopCoverageGate(cover, reject, noKL, loose, 1.3, 0.3);
}

SVS::LoopCoverageGate SafetyWindow(float ratio, float cover, float boost = 0.55f)
{
    return SVS::MakeLoopSafetyGate(ratio, 0.3793062121525012f, boost,
        cover, 0.05f, 0.15f, 0.10f, 1.38847956973777, 0.970433);
}
}

int main()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    Expect(Window(0.0f).Accepts(0.0), false, "zero coverage rejects");
    Expect(Window(0.019999f).Accepts(0.0), false, "below lower bound rejects");
    Expect(Window(0.02f).Accepts(0.0), false, "lower bound is rejected");
    Expect(Window(0.020001f).Accepts(1.3), true, "just above lower bound checks loose KL");
    Expect(Window(0.020001f).Accepts(1.300001), false, "window does not bypass excessive KL");
    Expect(Window(0.10f).Accepts(1.3), true, "loose KL equality passes");
    Expect(Window(0.10f).Accepts(1.300001), false, "loose KL excess rejects");
    Expect(Window(0.15f).Accepts(1.3), true, "loose coverage boundary is inclusive");
    Expect(Window(0.150001f).Accepts(0.3), true, "strict KL equality passes");
    Expect(Window(0.150001f).Accepts(0.300001), false, "strict KL excess rejects");
    Expect(Window(0.20f).Accepts(0.3), true, "upper review bound remains checked");
    Expect(Window(0.20f).Accepts(1.0), false, "upper review bound does not bypass strict KL");
    Expect(Window(0.200001f).Accepts(1000.0), true, "above upper bound skips excessive KL");
    Expect(Window(0.200001f).Accepts(inf), true, "skipped KL has no divergence veto");
    Expect(Window(0.200001f).Accepts(nan), true, "skipped KL needs no histogram");
    Expect(Window(0.10f).Accepts(nan), false, "required KL rejects unavailable divergence");
    Expect(Window(0.10f).Accepts(inf), false, "required KL rejects infinite divergence");
    Expect(Window(0.02f, 0.02f, 0.02f).Accepts(0.0), false, "equal bounds still reject lower bound");
    Expect(Window(0.020001f, 0.02f, 0.02f).Accepts(nan), true, "equal bounds create empty review window");
    Expect(Window(0.019f, 0.02f, 0.01f).Accepts(0.0), false, "coverage rejection takes precedence");
    Expect(Window(0.20f, 0.02f, 0.20f, 0.35f).Accepts(1.3), true, "default loose split can exceed review bound");
    Expect(Window(0.20f, 0.02f, 0.20f, 0.35f).Accepts(1.300001), false, "default review window checks loose KL");

    Expect(SafetyWindow(0.562232f, 0.112737f).Accepts(5.67195), true,
           "reported high ratio bypasses strict KL rejection");
    Expect(SafetyWindow(0.55f, 0.01f).Accepts(inf), true,
           "boost equality bypasses low coverage rejection");
    Expect(SafetyWindow(0.55f, 0.112737f).Accepts(nan), true,
           "boost does not require a historical histogram");
    Expect(SafetyWindow(0.55f, 0.112737f).check_kl, false,
           "boost skips divergence calculation");
    Expect(SafetyWindow(0.549999f, 0.112737f).Accepts(5.67195), false,
           "just below boost still requires strict KL");
    Expect(SafetyWindow(0.3793062121525012f, 0.150001f).Accepts(nan), true,
           "tau equality proceeds to normal coverage checks");
    Expect(SafetyWindow(0.3793f, 0.150001f).Accepts(nan), false,
           "below tau rejects before high coverage can skip KL");
    Expect(SafetyWindow(0.0f, 1.0f).Accepts(0.0), false,
           "no safe matches cannot pass the ratio gate");
    Expect(SafetyWindow(0.9f, 0.01f, 0.3793062121525012f).Accepts(0.0), false,
           "boost threshold equal to tau remains disabled");
    Expect(SafetyWindow(0.9f, 0.01f, 0.3798f).Accepts(0.0), false,
           "boost threshold within tau epsilon remains disabled");
    Expect(SafetyWindow(0.9f, 0.01f, -1.0f).Accepts(0.0), false,
           "negative clamped boost threshold remains disabled");
    Expect(SafetyWindow(1.0f, 0.01f, 1.5f).Accepts(nan), true,
           "boost threshold above one is clamped to one");
    Expect(SafetyWindow(0.999f, 0.01f, 1.5f).Accepts(0.0), false,
           "ratio below clamped threshold still checks coverage");
    Expect(SafetyWindow(0.5f, 0.05f).Accepts(0.0), false,
           "intermediate ratio retains low coverage rejection");
    Expect(SafetyWindow(0.5f, 0.10f).Accepts(1.3), true,
           "intermediate ratio retains loose KL acceptance");
    Expect(SafetyWindow(0.5f, 0.10f).Accepts(1.4), false,
           "intermediate ratio retains loose KL rejection");
    Expect(SafetyWindow(0.5f, 0.15f).Accepts(1.0), false,
           "intermediate ratio checks strict KL at upper boundary");
    Expect(SafetyWindow(0.5f, 0.150001f).Accepts(nan), true,
           "intermediate ratio skips KL above coverage window");

    std::cout << checks << " checks, " << failures << " failures" << std::endl;
    return failures ? 1 : 0;
}
