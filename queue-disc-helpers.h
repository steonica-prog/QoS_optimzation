#ifndef QUEUE_DISC_HELPERS_H
#define QUEUE_DISC_HELPERS_H

#include "ns3/traffic-control-module.h"
#include "simulation-config.h"
#include "classful-tbf-queue-disc.h"

using namespace ns3;

// Forward declarations and externs
extern std::vector<Ptr<ClassfulTbfQueueDisc>> g_classfulQDs;

/* ============================================================
 *  QueueDisc installation helpers (SAFE for ns-3.46.1):
 *   - Uninstall default root qdisc (after IP addressing!)
 *   - Install exactly what we want
 * ============================================================ */
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
static void
InstallEdgeTbf(Ptr<NetDevice> edgeDev,
               const std::string& rate,
               uint32_t burstBytes,
               uint32_t mtuBytes,
               const std::string& maxSize)
{
  TrafficControlHelper tmp;
  tmp.Uninstall(edgeDev);

  TrafficControlHelper tch;
  tch.SetRootQueueDisc("ns3::TbfQueueDisc",
                       "Rate", StringValue(rate),
                       "Burst", UintegerValue(burstBytes),
                       "Mtu", UintegerValue(mtuBytes),
                       "MaxSize", QueueSizeValue(QueueSize(maxSize)));

  QueueDiscContainer q = tch.Install(edgeDev);
  NS_ABORT_MSG_IF(q.GetN() == 0, "Failed to install Edge TBF root QueueDisc");
}

static void
InstallFogPfifoFast(Ptr<NetDevice> fogDev,
                    const std::string& maxSize)
{
  TrafficControlHelper tmp;
  tmp.Uninstall(fogDev);

  TrafficControlHelper tch;
  if (g_enableAQM && (g_aqmMode == "red" || g_aqmMode == "wred"))
  {
    if (g_aqmMode == "wred")
    {
      std::cerr << "WARNING: aqmMode=wred requested but WRED is not available; using RED" << std::endl;
    }
    tch.SetRootQueueDisc("ns3::RedQueueDisc",
                         "MaxSize", QueueSizeValue(QueueSize(maxSize)));
  }
  else
  {
    tch.SetRootQueueDisc("ns3::PfifoFastQueueDisc",
                         "MaxSize", QueueSizeValue(QueueSize(maxSize)));
  }

  QueueDiscContainer q = tch.Install(fogDev);
  NS_ABORT_MSG_IF(q.GetN() == 0, "Failed to install Fog root QueueDisc");

  if (q.GetN() > 0)
  {
    std::cerr << "[FOG_INSTALL] RootQdisc=" << q.Get(0)->GetInstanceTypeId().GetName() << " MaxSize=" << maxSize
              << "\n" << std::flush;
  }
}

static void
InstallEdgeClassfulTbf(Ptr<NetDevice> edgeDev,
                       uint32_t efKbps,
                       uint32_t af41Kbps,
                       uint32_t af11Kbps,
                       uint32_t beKbps,
                       const std::string& tbfRate,
                       uint32_t burstBytes,
                       uint32_t mtuBytes,
                       bool enableAdaptiveMQ,
                       uint32_t mqTotalBytes,
                       double mqMinEfShare,
                       double mqRebalanceInterval,
                       bool enableTracing,
                       const std::string& maxSize)
{
  TrafficControlHelper tmp;
  tmp.Uninstall(edgeDev);

  TrafficControlHelper tch;
  tch.SetRootQueueDisc("ns3::ClassfulTbfQueueDisc",
                       "EfRate", DataRateValue(DataRate(std::to_string(efKbps) + "kbps")),
                       "AfRate", DataRateValue(DataRate(std::to_string(af41Kbps) + "kbps")),
                       "Af11Rate", DataRateValue(DataRate(std::to_string(af11Kbps) + "kbps")),
                       "BgRate", DataRateValue(DataRate(std::to_string(beKbps) + "kbps")),
                       "Burst", UintegerValue(burstBytes),
                       "EnableAdaptiveMQ", BooleanValue(enableAdaptiveMQ),
                       "MqTotalBytes", UintegerValue(mqTotalBytes),
                       "MqMinEfShare", DoubleValue(mqMinEfShare),
                       "MqRebalanceInterval", TimeValue(Seconds(mqRebalanceInterval)),
                       "EnableTracing", BooleanValue(enableTracing),
                       "MaxSize", QueueSizeValue(QueueSize(maxSize)));

  QueueDiscContainer q = tch.Install(edgeDev);
  NS_ABORT_MSG_IF(q.GetN() == 0, "Failed to install Edge ClassfulTbf root QueueDisc");

  Ptr<ClassfulTbfQueueDisc> cqd = DynamicCast<ClassfulTbfQueueDisc>(q.Get(0));
  if (cqd) { g_classfulQDs.push_back(cqd); }

  if (q.GetN() > 0)
  {
    std::cerr << "[EDGE_INSTALL] RootQdisc=ClassfulTbfQueueDisc MaxSize=" << maxSize
              << " EF=" << efKbps << " AF41=" << af41Kbps << " AF11=" << af11Kbps << " BE=" << beKbps << "kbps TBF=" << tbfRate << "\n" << std::flush;
  }
}

// Legacy overload: efKbps only, hardcodes AF/AF11/BG rates
static void
InstallEdgeClassfulTbf(Ptr<NetDevice> edgeDev,
                       uint32_t efKbps,
                       const std::string& tbfRate,
                       uint32_t burstBytes,
                       uint32_t mtuBytes,
                       bool enableAdaptiveMQ,
                       uint32_t mqTotalBytes,
                       double mqMinEfShare,
                       double mqRebalanceInterval,
                       bool enableTracing,
                       const std::string& maxSize)
{
  TrafficControlHelper tmp;
  tmp.Uninstall(edgeDev);

  TrafficControlHelper tch;
  tch.SetRootQueueDisc("ns3::ClassfulTbfQueueDisc",
                       "EfRate", DataRateValue(DataRate(std::to_string(efKbps) + "kbps")),
                       "AfRate", DataRateValue(DataRate("200kbps")),
                       "Af11Rate", DataRateValue(DataRate("200kbps")),
                       "BgRate", DataRateValue(DataRate(tbfRate)),
                       "Burst", UintegerValue(burstBytes),
                       "EnableAdaptiveMQ", BooleanValue(enableAdaptiveMQ),
                       "MqTotalBytes", UintegerValue(mqTotalBytes),
                       "MqMinEfShare", DoubleValue(mqMinEfShare),
                       "MqRebalanceInterval", TimeValue(Seconds(mqRebalanceInterval)),
                       "EnableTracing", BooleanValue(enableTracing),
                       "MaxSize", QueueSizeValue(QueueSize(maxSize)));

  QueueDiscContainer q = tch.Install(edgeDev);
  NS_ABORT_MSG_IF(q.GetN() == 0, "Failed to install Edge ClassfulTbf root QueueDisc");

  // Store reference for time series logging
  Ptr<ClassfulTbfQueueDisc> cqd = DynamicCast<ClassfulTbfQueueDisc>(q.Get(0));
  if (cqd)
  {
    g_classfulQDs.push_back(cqd);
  }

  if (q.GetN() > 0)
  {
    std::cerr << "[EDGE_INSTALL] RootQdisc=ClassfulTbfQueueDisc MaxSize=" << maxSize
              << " EF=" << efKbps << "kbps TBF=" << tbfRate << "\n" << std::flush;
  }
}

static void
InstallFogClassfulTbf(Ptr<NetDevice> fogDev,
                      uint32_t efKbps, uint32_t af41Kbps, uint32_t af11Kbps, uint32_t beKbps,
                      uint32_t burstBytes, uint32_t mtuBytes,
                      bool enableAdaptiveMQ, uint32_t mqTotalBytes,
                      double mqMinEfShare, double mqRebalanceInterval,
                      bool enableTracing, const std::string& maxSize)
{
  TrafficControlHelper tmp;
  tmp.Uninstall(fogDev);

  TrafficControlHelper tch;
  tch.SetRootQueueDisc("ns3::ClassfulTbfQueueDisc",
                       "EfRate", DataRateValue(DataRate(std::to_string(efKbps) + "kbps")),
                       "AfRate", DataRateValue(DataRate(std::to_string(af41Kbps) + "kbps")),
                       "Af11Rate", DataRateValue(DataRate(std::to_string(af11Kbps) + "kbps")),
                       "BgRate", DataRateValue(DataRate(std::to_string(beKbps) + "kbps")),
                       "Burst", UintegerValue(burstBytes),
                       "EnableAdaptiveMQ", BooleanValue(enableAdaptiveMQ),
                       "MqTotalBytes", UintegerValue(mqTotalBytes),
                       "MqMinEfShare", DoubleValue(mqMinEfShare),
                       "MqRebalanceInterval", TimeValue(Seconds(mqRebalanceInterval)),
                       "EnableTracing", BooleanValue(enableTracing),
                       "MaxSize", QueueSizeValue(QueueSize(maxSize)));

  QueueDiscContainer q = tch.Install(fogDev);
  NS_ABORT_MSG_IF(q.GetN() == 0, "Failed to install Fog ClassfulTbf root QueueDisc");

  // Store reference for time series logging
  Ptr<ClassfulTbfQueueDisc> cqd = DynamicCast<ClassfulTbfQueueDisc>(q.Get(0));
  if (cqd)
  {
    g_classfulQDs.push_back(cqd);
  }

  if (q.GetN() > 0)
  {
    std::cerr << "[FOG_INSTALL] RootQdisc=ClassfulTbfQueueDisc MaxSize=" << maxSize
              << " EF=" << efKbps << " AF41=" << af41Kbps << " AF11=" << af11Kbps << " BE=" << beKbps << "kbps\n" << std::flush;
  }
}

#pragma GCC diagnostic pop

#endif // QUEUE_DISC_HELPERS_H