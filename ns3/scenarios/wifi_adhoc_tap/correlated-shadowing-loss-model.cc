#include "correlated-shadowing-loss-model.h"

#include "ns3/double.h"
#include "ns3/log.h"

#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("CorrelatedShadowingLossModel");
NS_OBJECT_ENSURE_REGISTERED(CorrelatedShadowingLossModel);

TypeId
CorrelatedShadowingLossModel::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::CorrelatedShadowingLossModel")
            .SetParent<PropagationLossModel>()
            .SetGroupName("Propagation")
            .AddConstructor<CorrelatedShadowingLossModel>()
            .AddAttribute("SigmaDb",
                          "Standard deviation of the shadowing loss (dB); 0 disables shadowing.",
                          DoubleValue(0.0),
                          MakeDoubleAccessor(&CorrelatedShadowingLossModel::m_sigmaDb),
                          MakeDoubleChecker<double>(0.0))
            .AddAttribute("DecorrelationDistance",
                          "Travelled distance (m) over which the shadowing autocorrelation falls to 1/e.",
                          DoubleValue(10.0),
                          MakeDoubleAccessor(&CorrelatedShadowingLossModel::m_decorrM),
                          MakeDoubleChecker<double>(1e-9));
    return tid;
}

CorrelatedShadowingLossModel::CorrelatedShadowingLossModel()
    : m_sigmaDb(0.0),
      m_decorrM(10.0)
{
    m_normal = CreateObject<NormalRandomVariable>(); // mean 0, variance 1
}

double
CorrelatedShadowingLossModel::DoCalcRxPower(double txPowerDbm,
                                            Ptr<MobilityModel> a,
                                            Ptr<MobilityModel> b) const
{
    // key by address order so (a,b) and (b,a) share one state
    const bool swapped = PeekPointer(b) < PeekPointer(a);
    const MobilityModel* lo = swapped ? PeekPointer(b) : PeekPointer(a);
    const MobilityModel* hi = swapped ? PeekPointer(a) : PeekPointer(b);
    const Vector posLo = lo->GetPosition();
    const Vector posHi = hi->GetPosition();

    auto it = m_pairs.find({lo, hi});
    if (it == m_pairs.end())
    {
        PairState st{m_sigmaDb * m_normal->GetValue(), posLo, posHi};
        it = m_pairs.emplace(std::make_pair(lo, hi), st).first;
    }
    else
    {
        PairState& st = it->second;
        const double d = CalculateDistance(posLo, st.lastLo) + CalculateDistance(posHi, st.lastHi);
        if (d > 0.0)
        {
            const double rho = std::exp(-d / m_decorrM);
            st.s = rho * st.s + std::sqrt(1.0 - rho * rho) * m_sigmaDb * m_normal->GetValue();
            st.lastLo = posLo;
            st.lastHi = posHi;
        }
    }
    return txPowerDbm - it->second.s;
}

int64_t
CorrelatedShadowingLossModel::DoAssignStreams(int64_t stream)
{
    m_normal->SetStream(stream);
    return 1;
}

} // namespace ns3
