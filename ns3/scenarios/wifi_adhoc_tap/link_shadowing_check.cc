// Self-check of CorrelatedShadowingLossModel (no TAP devices, no YAML). Prints PASS/FAIL per check and returns
// non-zero on any FAIL. Run through tests/link_shadowing.sh.
#include "correlated-shadowing-loss-model.h"

#include "ns3/constant-position-mobility-model.h"
#include "ns3/core-module.h"
#include "ns3/double.h"

#include <cmath>
#include <cstdio>
#include <vector>

using namespace ns3;

namespace
{
int g_fail = 0;

void
Report(const char* name, bool ok, const char* detail)
{
    std::printf("%s  %s  %s\n", ok ? "PASS" : "FAIL", name, detail);
    if (!ok)
    {
        ++g_fail;
    }
}

struct Rig
{
    Ptr<CorrelatedShadowingLossModel> model;
    Ptr<ConstantPositionMobilityModel> a;
    Ptr<ConstantPositionMobilityModel> b;
};

Rig
MakeRig(double sigmaDb, double decorrM)
{
    Rig r;
    r.model = CreateObject<CorrelatedShadowingLossModel>();
    r.model->SetAttribute("SigmaDb", DoubleValue(sigmaDb));
    r.model->SetAttribute("DecorrelationDistance", DoubleValue(decorrM));
    r.model->AssignStreams(7);
    r.a = CreateObject<ConstantPositionMobilityModel>();
    r.b = CreateObject<ConstantPositionMobilityModel>();
    r.a->SetPosition(Vector(0, 0, 0));
    r.b->SetPosition(Vector(0, 0, 0));
    return r;
}

// Shadowing loss in dB (a transmit power of 0 dBm makes the received power the negative loss).
double
Loss(const Rig& r)
{
    return -r.model->CalcRxPower(0.0, r.a, r.b);
}

// Moves node b by stepM along x before every sample.
std::vector<double>
Walk(Rig& r, uint32_t steps, double stepM)
{
    std::vector<double> v;
    v.reserve(steps);
    for (uint32_t i = 0; i < steps; ++i)
    {
        r.b->SetPosition(Vector((i + 1) * stepM, 0, 0));
        v.push_back(Loss(r));
    }
    return v;
}
} // namespace

int
main()
{
    char buf[160];

    { // sigma: independent-ish samples (100 m steps >> decorrelation distance 1 m)
        Rig r = MakeRig(6.0, 1.0);
        auto v = Walk(r, 20000, 100.0);
        double m = 0;
        for (double x : v)
        {
            m += x;
        }
        m /= v.size();
        double ss = 0;
        for (double x : v)
        {
            ss += (x - m) * (x - m);
        }
        const double sd = std::sqrt(ss / (v.size() - 1));
        std::snprintf(buf, sizeof buf, "std %.3f dB (6 +- 0.18), mean %.3f dB (0 +- 0.15)", sd, m);
        Report("sigma", std::fabs(sd - 6.0) <= 0.18 && std::fabs(m) <= 0.15, buf);
    }

    { // correlation: lag-1 autocorrelation of 1 m steps = exp(-1/10)
        Rig r = MakeRig(6.0, 10.0);
        auto v = Walk(r, 50000, 1.0);
        double m = 0;
        for (double x : v)
        {
            m += x;
        }
        m /= v.size();
        double num = 0;
        double den = 0;
        for (size_t i = 0; i < v.size(); ++i)
        {
            den += (v[i] - m) * (v[i] - m);
            if (i + 1 < v.size())
            {
                num += (v[i] - m) * (v[i + 1] - m);
            }
        }
        const double rho = num / den;
        const double want = std::exp(-0.1);
        std::snprintf(buf, sizeof buf, "lag-1 autocorrelation %.4f (%.4f +- 0.02)", rho, want);
        Report("correlation", std::fabs(rho - want) <= 0.02, buf);
    }

    { // symmetric
        Rig r = MakeRig(6.0, 10.0);
        r.b->SetPosition(Vector(30, 0, 0));
        const double ab = r.model->CalcRxPower(0.0, r.a, r.b);
        const double ba = r.model->CalcRxPower(0.0, r.b, r.a);
        std::snprintf(buf, sizeof buf, "a->b %.6f dBm, b->a %.6f dBm", ab, ba);
        Report("symmetric", ab == ba, buf);
    }

    { // static is constant
        Rig r = MakeRig(6.0, 10.0);
        r.b->SetPosition(Vector(30, 0, 0));
        const double x = Loss(r);
        const double y = Loss(r);
        std::snprintf(buf, sizeof buf, "%.6f dB then %.6f dB", x, y);
        Report("static is constant", x == y, buf);
    }

    { // zero sigma
        Rig r = MakeRig(0.0, 10.0);
        auto v = Walk(r, 100, 5.0);
        bool ok = true;
        for (double x : v)
        {
            ok = ok && x == 0.0;
        }
        Report("zero sigma", ok, "loss exactly 0 dB over 100 steps");
    }

    { // repeatable
        Rig r1 = MakeRig(6.0, 10.0);
        Rig r2 = MakeRig(6.0, 10.0);
        auto v1 = Walk(r1, 100, 3.0);
        auto v2 = Walk(r2, 100, 3.0);
        Report("repeatable", v1 == v2, "two models, same stream, identical 100-step sequences");
    }

    return g_fail == 0 ? 0 : 1;
}
