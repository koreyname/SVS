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

    std::cout << checks << " checks, " << failures << " failures" << std::endl;
    return failures ? 1 : 0;
}
