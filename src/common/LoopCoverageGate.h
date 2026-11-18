#ifndef SVS_LOOP_COVERAGE_GATE_H
#define SVS_LOOP_COVERAGE_GATE_H

namespace SVS
{

struct LoopCoverageGate
{
    bool reject;
    bool check_kl;
    double kl_limit;

    bool Accepts(double divergence) const
    {
        return !reject && (!check_kl || divergence <= kl_limit);
    }
};

// Review KL only in (rejectCoverage, noKLCoverage]. High coverage skips KL.
inline LoopCoverageGate MakeLoopCoverageGate(float coverage,
                                              float rejectCoverage,
                                              float noKLCoverage,
                                              float looseCoverage,
                                              double looseKL,
                                              double strictKL)
{
    if(coverage <= rejectCoverage)
        return {true, false, 0.0};
    if(coverage > noKLCoverage)
        return {false, false, 0.0};
    return {false, true, coverage <= looseCoverage ? looseKL : strictKL};
}

} // namespace SVS

#endif // SVS_LOOP_COVERAGE_GATE_H
