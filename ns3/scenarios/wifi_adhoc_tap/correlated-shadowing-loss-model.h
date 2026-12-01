#ifndef CORRELATED_SHADOWING_LOSS_MODEL_H
#define CORRELATED_SHADOWING_LOSS_MODEL_H

#include "ns3/mobility-model.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/random-variable-stream.h"

#include <map>
#include <utility>

namespace ns3
{

/**
 * Log-normal shadowing that is correlated along the motion of the nodes.
 *
 * Per unordered node pair there is one shadowing value s (dB, loss, so rx = tx - s). On first use s = sigma * N(0,1).
 * When either node has moved since the last evaluation, with D = |pos_a - last_a| + |pos_b - last_b| (m),
 *   rho = exp(-D / DecorrelationDistance),  s <- rho * s + sqrt(1 - rho^2) * sigma * N(0,1)
 * which is the first-order autoregressive model of M. Gudmundson, "Correlation model for shadow fading in mobile radio
 * systems," Electronics Letters 27(23), 1991. It keeps the marginal distribution N(0, sigma^2) for any step size.
 *
 * Modeling assumptions: the process is driven by travelled distance only (no time term), pairs are independent of each
 * other (real shadowing of links sharing a node is correlated; not modeled), and the summed displacement of both
 * endpoints is used as the decorrelation distance argument. With D = 0 the stored s is returned unchanged, so extra
 * evaluations (e.g. a per-pair signal logger) do not disturb the process. State is mutable because
 * PropagationLossModel::DoCalcRxPower is const.
 */
class CorrelatedShadowingLossModel : public PropagationLossModel
{
  public:
    static TypeId GetTypeId();
    CorrelatedShadowingLossModel();

  private:
    double DoCalcRxPower(double txPowerDbm,
                         Ptr<MobilityModel> a,
                         Ptr<MobilityModel> b) const override;
    int64_t DoAssignStreams(int64_t stream) override;

    struct PairState
    {
        double s;       //!< current shadowing loss, dB
        Vector lastLo;  //!< position of the lower-address node at the last update
        Vector lastHi;  //!< position of the higher-address node at the last update
    };

    double m_sigmaDb;            //!< standard deviation, dB (0 disables shadowing)
    double m_decorrM;            //!< decorrelation distance, m
    Ptr<NormalRandomVariable> m_normal;
    mutable std::map<std::pair<const MobilityModel*, const MobilityModel*>, PairState> m_pairs;
};

} // namespace ns3

#endif
