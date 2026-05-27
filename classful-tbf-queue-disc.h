#ifndef CLASSFUL_TBF_QUEUE_DISC_H
#define CLASSFUL_TBF_QUEUE_DISC_H

#include "ns3/traffic-control-module.h"
#include "simulation-config.h"
#include "utils.h"

using namespace ns3;

// Forward declarations - now included from utils.h
// static void QdEnqueueTracer(Ptr<const QueueDiscItem> item);
// static void QdDequeueTracer(Ptr<const QueueDiscItem> item);
// static void QdDropTracer(Ptr<const QueueDiscItem> item);
// static void QdDropTracerQD(Ptr<const QueueDiscItem> item, const char* reason);
// static bool ShouldTrace(uint8_t dscp);

// Classful root queue-disc with three token buckets (EF/AF/BG).
// This keeps all shaping logic in the root queue-disc (no child qdiscs that require their own send-callback),
// so it works on single-TX-queue NetDevices.
class ClassfulTbfQueueDisc : public QueueDisc
{
public:
  static TypeId GetTypeId()
  {
    static TypeId tid = TypeId("ns3::ClassfulTbfQueueDisc")
                             .SetParent<QueueDisc>()
                             .SetGroupName("TrafficControl")
                             .AddConstructor<ClassfulTbfQueueDisc>()
                             .AddAttribute("EfRate",
                                           "EF class target rate (e.g., 100kbps)",
                                           DataRateValue(DataRate("100kbps")),
                                           MakeDataRateAccessor(&ClassfulTbfQueueDisc::m_efRate),
                                           MakeDataRateChecker())
                             .AddAttribute("AfRate",
                                           "AF class target rate",
                                           DataRateValue(DataRate("200kbps")),
                                           MakeDataRateAccessor(&ClassfulTbfQueueDisc::m_afRate),
                                           MakeDataRateChecker())
                             .AddAttribute("Af11Rate",
                                           "AF11 (Background UDP) class target rate",
                                           DataRateValue(DataRate("300kbps")),
                                           MakeDataRateAccessor(&ClassfulTbfQueueDisc::m_af11Rate),
                                           MakeDataRateChecker())
                             .AddAttribute("BgRate",
                                           "BG/BE class target rate (Bulk TCP)",
                                           DataRateValue(DataRate("500kbps")),
                                           MakeDataRateAccessor(&ClassfulTbfQueueDisc::m_bgRate),
                                           MakeDataRateChecker())
                             .AddAttribute("Burst",
                                           "Burst in bytes (max tokens)",
                                           UintegerValue(65536),
                                           MakeUintegerAccessor(&ClassfulTbfQueueDisc::m_burstBytes),
                                           MakeUintegerChecker<uint32_t>())
                             .AddAttribute("EnableAdaptiveMQ",
                                           "Enable adaptive multi-queue enqueue/drop policy",
                                           BooleanValue(false),
                                           MakeBooleanAccessor(&ClassfulTbfQueueDisc::m_enableAdaptiveMQ),
                                           MakeBooleanChecker())
                             .AddAttribute("MqTotalBytes",
                                           "Total bytes allocated across internal multi-queues",
                                           UintegerValue(65536),
                                           MakeUintegerAccessor(&ClassfulTbfQueueDisc::m_mqTotalBytes),
                                           MakeUintegerChecker<uint32_t>())
                             .AddAttribute("MqMinEfShare",
                                           "Minimum fraction (0-1) of total bytes reserved for EF",
                                           DoubleValue(0.1),
                                           MakeDoubleAccessor(&ClassfulTbfQueueDisc::m_mqMinEfShare),
                                           MakeDoubleChecker<double>())
                             .AddAttribute("MqRebalanceInterval",
                                           "Interval for adaptive rebalance",
                                           TimeValue(Seconds(1.0)),
                                           MakeTimeAccessor(&ClassfulTbfQueueDisc::m_mqRebalanceInterval),
                                           MakeTimeChecker())
                             .AddAttribute("EnableTracing",
                                           "Enable packet tracing (logs Enqueue/Drop/Dequeue for EF)",
                                           BooleanValue(false),
                                           MakeBooleanAccessor(&ClassfulTbfQueueDisc::m_enableTracing),
                                           MakeBooleanChecker())
                             // Explicitly add MaxSize attribute accessor for the base QueueDisc class
                             .AddAttribute("MaxSize",
                                           "The maximum size of the queue-disc",
                                           QueueSizeValue(QueueSize("2000p")),
                                           MakeQueueSizeAccessor(&QueueDisc::SetMaxSize, &QueueDisc::GetMaxSize),
                                           MakeQueueSizeChecker());
    return tid;
  }

  ClassfulTbfQueueDisc()
  {
    for (int i = 0; i < 4; ++i)
    {
      m_tokens[i] = 10000.0;  // Initialize with sufficient tokens for initial packets
      m_lastBandwidthCheck[i] = Simulator::Now();
      m_bandwidthBytes[i] = 0;
    }
    m_lastRefill = Simulator::Now();
  }

  // Expose MQ stats for external reporting (4 bands: EF, AF41, AF11, BE)
  void GetMqStats(uint64_t &efDropped, uint64_t &af41Dropped, uint64_t &af11Dropped, uint64_t &beDropped, 
                  uint32_t &efAlloc, uint32_t &af41Alloc, uint32_t &af11Alloc, uint32_t &beAlloc, bool &enabled) const
  {
    efDropped = m_dropped[0];
    af41Dropped = m_dropped[1];
    af11Dropped = m_dropped[2];
    beDropped = m_dropped[3];
    efAlloc = m_mqBytes[0];
    af41Alloc = m_mqBytes[1];
    af11Alloc = m_mqBytes[2];
    beAlloc = m_mqBytes[3];
    enabled = m_enableAdaptiveMQ;
  }

  // Get total drops for a specific band
  uint64_t GetTotalDrops(uint32_t band) const
  {
    if (band < 4)
      return m_dropped[band];
    return 0;
  }

  // Get band rate for a specific band (moved from private for logging access)
  DataRate GetBandRate(uint32_t b) const;

  // Get current bandwidth utilization (bytes/sec) for a specific band
  double GetBandwidthKbps(uint32_t band) const
  {
    if (band < 4)
    {
      Time now = Simulator::Now();
      Time elapsed = now - m_lastBandwidthCheck[band];
      if (elapsed.GetSeconds() > 0)
      {
        double bytesPerSec = m_bandwidthBytes[band] / elapsed.GetSeconds();
        return bytesPerSec * 8.0 / 1000.0; // Convert to Kbps
      }
    }
    return 0.0;
  }

  // Reset bandwidth counters (called by time-series logging)
  void ResetBandwidthCounters()
  {
    for (int i = 0; i < 4; ++i)
    {
      m_lastBandwidthCheck[i] = Simulator::Now();
      m_bandwidthBytes[i] = 0;
    }
  }

  // Get current queue size in bytes for a specific band
  uint32_t GetNBytes(uint32_t band) const
  {
    if (band < GetNInternalQueues())
    {
      Ptr<Queue<QueueDiscItem>> internalQ = GetInternalQueue(band);
      if (internalQ)
        return internalQ->GetNBytes();
    }
    return 0;
  }

private:
  // band indices: 0=EF,1=AF,2=BG
  bool DoEnqueue(Ptr<QueueDiscItem> item) override;
  Ptr<QueueDiscItem> DoDequeue() override;
  Ptr<const QueueDiscItem> DoPeek() override;
  bool CheckConfig() override;
  void DoDispose() override;
  void InitializeParams() override;
  void RefillTokens();
  void AdaptiveRebalance();
  uint32_t ClassifyPacketToBand(Ptr<QueueDiscItem> item) const;

  // Helper to extract port from QueueDiscItem's address
  uint16_t GetPortFromItem(Ptr<const QueueDiscItem> item) const
  {
    const Address &addr = item->GetAddress();
    if (InetSocketAddress::IsMatchingType(addr))
    {
      return InetSocketAddress::ConvertFrom(addr).GetPort();
    }
    return 0;
  }

private:
  Time m_lastRefill{Seconds(0)};
  double m_tokens[4];  // 4 bands: EF, AF41, AF11, BE

  DataRate m_efRate{DataRate("100kbps")};    // Band 0: Voice (EF)
  DataRate m_afRate{DataRate("200kbps")};    // Band 1: Video (AF41)
  DataRate m_af11Rate{DataRate("300kbps")};  // Band 2: Background UDP (AF11)
  DataRate m_bgRate{DataRate("500kbps")};    // Band 3: Bulk TCP (BE)
  uint32_t m_burstBytes{65536};

  // Adaptive Multi-Queue (MQ) members (4 bands)
  bool m_enableAdaptiveMQ{false};
  uint32_t m_mqTotalBytes{65536};
  double m_mqMinEfShare{0.1};
  Time m_mqRebalanceInterval{Seconds(1.0)};
  uint32_t m_mqBytes[4]{0,0,0,0};
  uint64_t m_dropped[4]{0,0,0,0};
  EventId m_rebalanceEvent;
  
  // Bandwidth tracking
  uint64_t m_bandwidthBytes[4]{0,0,0,0};
  Time m_lastBandwidthCheck[4];
  
  // Hysteresis and smoothing for adaptive rebalancing
  double m_ewmaDrops[4]{0,0,0,0};        // EWMA-smoothed drop rates
  uint32_t m_consecutiveEfDropIntervals{0}; // Hysteresis counter

  // Pending dequeue-retry event (prevents scheduling avalanche)
  EventId m_pendingDequeueEvent;

  // Tracing
  bool m_enableTracing{false};
};

#endif // CLASSFUL_TBF_QUEUE_DISC_H