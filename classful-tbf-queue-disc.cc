#include <ns3/object.h>
#include "classful-tbf-queue-disc.h"
NS_OBJECT_ENSURE_REGISTERED(ClassfulTbfQueueDisc);
#include "utils.h"
#include <ns3/log.h>
#include <ns3/traffic-control-module.h>
#include <ns3/network-module.h>
#include <ns3/internet-module.h>
#include <iostream>
#include <algorithm>

NS_LOG_COMPONENT_DEFINE("ClassfulTbfQueueDisc");

bool ClassfulTbfQueueDisc::DoEnqueue(Ptr<QueueDiscItem> item)
{
  uint32_t band = ClassifyPacketToBand(item);

  uint8_t dscp = 0;
  if (Ptr<Ipv4QueueDiscItem> ipv4Item = DynamicCast<Ipv4QueueDiscItem>(item))
  {
    dscp = ipv4Item->GetHeader().GetDscp();
  }

  const bool traceThis = m_enableTracing && ShouldTrace(dscp);

  // Entry trace - use NS_LOG for performance (compile-time removal when not needed)
  if (traceThis && g_traceVerbosity >= 2)
  {
    NS_LOG_DEBUG("QD(" << this << ") DoEnqueue band=" << band << " dscp=" << static_cast<uint32_t>(dscp)
                << " size=" << item->GetSize()
                << " intQBytes=" << (GetInternalQueue(band) ? GetInternalQueue(band)->GetNBytes() : 0));
  }

  // Ensure we use internal queues so that statistics and traces are handled by base class
  if (GetNInternalQueues() == 0)
  {
    NS_LOG_ERROR("Internal queues not initialized");
    if (traceThis && g_traceVerbosity >= 1)
    {
      NS_LOG_WARN("QD(" << this << ") DROP band=" << band << " reason=Internal queues not initialized size=" << item->GetSize());
    }
    DropBeforeEnqueue(item, "Internal queues not initialized");
    ++m_dropped[band];
    return false;
  }

  // Check overall queue-disc limit — priority-aware dropping
  if (GetCurrentSize() + item > GetMaxSize())
  {
    // Try to drop a packet from a LOWER priority band to make room
    bool freedSpace = false;
    for (int victim = 3; victim > static_cast<int>(band); --victim)
    {
      if (GetInternalQueue(victim)->GetNPackets() > 0)
      {
        Ptr<QueueDiscItem> dropped = GetInternalQueue(victim)->Dequeue();
        if (dropped)
        {
          if (traceThis && g_traceVerbosity >= 1)
          {
            NS_LOG_INFO("QD(" << this << ") PRIORITY-DROP victimBand=" << victim
                       << " to admit band=" << band << " dscp=" << static_cast<uint32_t>(dscp));
          }
          DropAfterDequeue(dropped, "Priority drop for higher-class traffic");
          ++m_dropped[victim];
          freedSpace = true;
          break;  // freed one packet, enough room
        }
      }
    }

    // If we couldn't free space (no lower-priority packets), drop the incoming packet
    if (!freedSpace)
    {
      if (traceThis && g_traceVerbosity >= 1)
      {
        NS_LOG_WARN("QD(" << this << ") DROP band=" << band << " reason=Queue disc limit exceeded size=" << item->GetSize());
      }
      DropBeforeEnqueue(item, "Queue disc limit exceeded");
      ++m_dropped[band];
      return false;
    }
  }

  uint32_t pktSize = item->GetSize();

  if (m_enableAdaptiveMQ)
  {
    uint32_t curBytes = GetInternalQueue(band)->GetNBytes();
    if (curBytes + pktSize <= m_mqBytes[band])
    {
      return GetInternalQueue(band)->Enqueue(item);
    }

    // Try to preempt lower priority bands to make room
    auto preemptFrom = [&](uint32_t fromBand, const char* reasonPrefix) {
      bool removed = false;
      while (GetInternalQueue(fromBand)->GetNBytes() > 0 && (GetInternalQueue(band)->GetNBytes() + pktSize > m_mqBytes[band]))
      {
        Ptr<QueueDiscItem> dropped = GetInternalQueue(fromBand)->Dequeue();
        if (dropped)
        {
          uint8_t droppedDscp = 0;
          if (Ptr<Ipv4QueueDiscItem> ipv4Dropped = DynamicCast<Ipv4QueueDiscItem>(dropped))
          {
            droppedDscp = ipv4Dropped->GetHeader().GetDscp();
          }

          const bool traceDropped = m_enableTracing && ShouldTrace(droppedDscp);
          if (traceDropped && g_traceVerbosity >= 2)
          {
            NS_LOG_DEBUG("QD(" << this << ") PREEMPT fromBand=" << fromBand
                        << " dscp=" << static_cast<uint32_t>(droppedDscp) << " size=" << dropped->GetSize());
          }

          // Use DropAfterDequeue (not DropBeforeEnqueue) because the packet was
          // already enqueued into the internal queue — we dequeued it above.
          DropAfterDequeue(dropped, std::string(reasonPrefix).append(" (preempt)").c_str());
          ++m_dropped[fromBand];
          removed = true;
        }
        else
        {
          break;
        }
      }
      return removed;
    };

    if (band == 0)
    {
      // EF incoming: try to steal from BG then AF
      preemptFrom(2, "Preempted for EF");
      preemptFrom(1, "Preempted for EF");
    }
    else if (band == 1)
    {
      // AF incoming: try to steal from BG
      preemptFrom(2, "Preempted for AF");
    }

    // Try enqueue again
    if (GetInternalQueue(band)->GetNBytes() + pktSize <= m_mqBytes[band])
    {
      if (traceThis && g_traceVerbosity >= 2)
      {
        std::cout << Simulator::Now().GetSeconds() << ": QD(" << this << ") ENQ after preemption band=" << band
                  << " dscp=" << static_cast<uint32_t>(dscp) << " size=" << pktSize << "\n" << std::flush;
      }
      return GetInternalQueue(band)->Enqueue(item);
    }

    // No room even after preemption
    if (traceThis && g_traceVerbosity >= 1)
    {
      std::cout << Simulator::Now().GetSeconds() << ": QD(" << this << ") DROP(uncond) band=" << band << " reason=MQ full size=" << item->GetSize() << "\n" << std::flush;
    }
    DropBeforeEnqueue(item, "MQ full");
    ++m_dropped[band];
    return false;
  }

  // Fallback: normal enqueue
  return GetInternalQueue(band)->Enqueue(item);
}

Ptr<QueueDiscItem> ClassfulTbfQueueDisc::DoDequeue()
{
  // Entry trace - use NS_LOG for performance
  if (m_enableTracing && g_traceVerbosity >= 2)
  {
    NS_LOG_DEBUG("QD(" << this << ") ENTER DoDequeue");
  }
  RefillTokens();

  Ptr<QueueDiscItem> item;
  double minWaitSeconds = 1e9;  // Track earliest time any band can dequeue

  // Priority: EF(0) > AF41(1) > AF11(2) > BE(3)
  for (uint32_t b = 0; b < 4; ++b)
  {
    if (GetInternalQueue(b)->GetNPackets() > 0)
    {
      Ptr<const QueueDiscItem> pitem = GetInternalQueue(b)->Peek();
      uint32_t pktSize = pitem->GetSize();
      uint64_t rateBps = GetBandRate(b).GetBitRate();
      if (rateBps == 0)
      {
        // No rate set, allow to pass
        return GetInternalQueue(b)->Dequeue();
      }
      if (m_tokens[b] + 0.5 >= static_cast<double>(pktSize)) // allow small margin
      {
        Ptr<QueueDiscItem> dequeued = GetInternalQueue(b)->Dequeue();
        if (m_enableTracing && dequeued)
        {
          uint8_t dequeuedDscp = 0;
          if (Ptr<Ipv4QueueDiscItem> ipv4Dequeued = DynamicCast<Ipv4QueueDiscItem>(dequeued))
          {
            dequeuedDscp = ipv4Dequeued->GetHeader().GetDscp();
          }

          const bool traceDequeued = ShouldTrace(dequeuedDscp);
          if (traceDequeued && g_traceVerbosity >= 2)
          {
            NS_LOG_DEBUG("QD(" << this << ") DEQ band=" << b
                        << " dscp=" << static_cast<uint32_t>(dequeuedDscp) << " size=" << dequeued->GetSize());
          }
        }
        m_tokens[b] -= pktSize;
        
        // Track bandwidth: add packet size to bandwidth counter for this band
        m_bandwidthBytes[b] += pktSize;
        
        return dequeued;
      }
      else
      {
        // Not enough tokens — calculate wait time for this band
        double deficitBytes = static_cast<double>(pktSize) - m_tokens[b];
        double neededSeconds = (deficitBytes * 8.0) / static_cast<double>(rateBps);
        if (neededSeconds < minWaitSeconds)
        {
          minWaitSeconds = neededSeconds;
        }
        // Continue checking lower-priority bands (they may have tokens)
      }
    }
  }

  // No band could dequeue; schedule a single Run() for the earliest available band
  // Guard: only schedule if no pending dequeue event already exists
  if (minWaitSeconds < 1e9 && !m_pendingDequeueEvent.IsPending())
  {
    if (minWaitSeconds < 1e-6) minWaitSeconds = 1e-6;
    m_pendingDequeueEvent = Simulator::Schedule(Seconds(minWaitSeconds), &QueueDisc::Run, this);
  }

  return nullptr;
}

Ptr<const QueueDiscItem> ClassfulTbfQueueDisc::DoPeek()
{
  for (uint32_t b = 0; b < 4; ++b)
  {
    if (GetInternalQueue(b)->GetNPackets() > 0)
    {
      return GetInternalQueue(b)->Peek();
    }
  }
  return nullptr;
}

bool ClassfulTbfQueueDisc::CheckConfig()
{
  // We use internal queues, so ensure there are no child queue discs configured
  if (GetNQueueDiscClasses() > 0)
  {
    NS_LOG_ERROR("ClassfulTbfQueueDisc does not accept child queue discs");
    return false;
  }

  if (GetNInternalQueues() == 0)
  {
    // create 4 drop-tail internal queues (EF, AF41, AF11, BE)
    for (uint8_t i = 0; i < 4; ++i)
    {
      AddInternalQueue(CreateObjectWithAttributes<DropTailQueue<QueueDiscItem>>("MaxSize", QueueSizeValue(GetMaxSize())));
    }

    // Attach trace callbacks to internal DropTailQueues to capture enqueue/dequeue/drop events
    if (m_enableTracing)
    {
      for (uint8_t i = 0; i < 4; ++i)  // All 4 bands: EF, AF41, AF11, BE
      {
        Ptr<Queue<QueueDiscItem>> iq = GetInternalQueue(i);
        if (iq)
        {
          iq->TraceConnectWithoutContext("Enqueue", MakeCallback(&QdEnqueueTracer));
          iq->TraceConnectWithoutContext("Dequeue", MakeCallback(&QdDequeueTracer));
          iq->TraceConnectWithoutContext("Drop", MakeCallback(&QdDropTracer));
          NS_LOG_DEBUG("QD(" << this << ") Attached child queue traces band=" << static_cast<int>(i) << " ptr=" << iq);
        }
      }
    }
  }

  if (GetNInternalQueues() < 4)
  {
    NS_LOG_ERROR("ClassfulTbfQueueDisc needs 4 internal queues (EF, AF41, AF11, BE)");
    return false;
  }

  return true;
}

void ClassfulTbfQueueDisc::DoDispose()
{
  if (m_rebalanceEvent.IsPending())
  {
    Simulator::Cancel(m_rebalanceEvent);
  }
  if (m_pendingDequeueEvent.IsPending())
  {
    Simulator::Cancel(m_pendingDequeueEvent);
  }
  QueueDisc::DoDispose();
}

void ClassfulTbfQueueDisc::InitializeParams()
{
  m_lastRefill = Simulator::Now();
  m_tokens[0] = m_tokens[1] = m_tokens[2] = m_tokens[3] = static_cast<double>(m_burstBytes);

  if (m_enableAdaptiveMQ)
  {
    // Allocate MQ bytes across 4 bands: EF gets min share, rest split among AF41/AF11/BE
    uint32_t total = m_mqTotalBytes;
    uint32_t ef = std::max<uint32_t>(1u, static_cast<uint32_t>(static_cast<double>(total) * m_mqMinEfShare));
    uint32_t rem = (total > ef) ? (total - ef) : 0u;
    uint32_t af41 = rem / 3;    // AF41 (Video)
    uint32_t af11 = rem / 3;    // AF11 (Background UDP)
    uint32_t be = rem - af41 - af11;  // BE (Bulk TCP)
    m_mqBytes[0] = ef; m_mqBytes[1] = af41; m_mqBytes[2] = af11; m_mqBytes[3] = be;

    // Apply sizes to internal queues (if created)
    for (uint32_t b = 0; b < 4; ++b)
    {
      if (GetNInternalQueues() > b && GetInternalQueue(b) != nullptr)
      {
        GetInternalQueue(b)->SetAttribute("MaxSize", QueueSizeValue(QueueSize(QueueSizeUnit::BYTES, m_mqBytes[b])));
      }
    }

    // schedule periodic rebalance
    m_rebalanceEvent = Simulator::Schedule(m_mqRebalanceInterval, &ClassfulTbfQueueDisc::AdaptiveRebalance, this);
  }
}

void ClassfulTbfQueueDisc::RefillTokens()
{
  Time now = Simulator::Now();
  double dt = (now - m_lastRefill).GetSeconds();
  if (dt <= 0.0)
    return;

  m_lastRefill = now;
  double ratesBps[4] = {
    static_cast<double>(m_efRate.GetBitRate()),    // Band 0: EF
    static_cast<double>(m_afRate.GetBitRate()),    // Band 1: AF41
    static_cast<double>(m_af11Rate.GetBitRate()),  // Band 2: AF11
    static_cast<double>(m_bgRate.GetBitRate())     // Band 3: BE
  };
  for (int b = 0; b < 4; ++b)
  {
    double addBytes = (ratesBps[b] * dt) / 8.0;
    m_tokens[b] = std::min(static_cast<double>(m_burstBytes), m_tokens[b] + addBytes);
  }
}

void ClassfulTbfQueueDisc::AdaptiveRebalance()
{
  if (!m_enableAdaptiveMQ)
    return;

  // === Improved Adaptive MQ with Hysteresis and Smoothing ===
  // - Hysteresis: Only act if drops exceed threshold for consecutive intervals
  // - Smoothing: EWMA-based drop rate tracking
  // - Stability: Minimum/maximum bounds on reallocation
  // - Cascading: BE → AF11 → AF41 when donor depleted
  
  const uint32_t DROP_THRESHOLD = 2;          // Minimum drops before reacting
  const double EWMA_ALPHA = 0.3;              // Smoothing factor (0-1, lower = more smoothing)
  const uint32_t MIN_DONOR_PERCENT = 2;       // Donor must have >2% of total to give (cascade threshold)
  const uint32_t MAX_STEAL_PERCENT = 15;      // Maximum % to steal from donor queue per interval
  const uint32_t HYSTERESIS_COUNT = 2;        // Consecutive intervals needed to trigger
  
  // Calculate minimum donor bytes as percentage of total (scales with buffer size)
  const uint32_t MIN_STEAL_BYTES = std::max<uint32_t>(64u, m_mqTotalBytes * MIN_DONOR_PERCENT / 100);
  
  // Update EWMA drop counters for all 4 bands
  for (uint32_t b = 0; b < 4; ++b)
  {
    m_ewmaDrops[b] = EWMA_ALPHA * m_dropped[b] + (1.0 - EWMA_ALPHA) * m_ewmaDrops[b];
  }
  
  // Hysteresis: Track consecutive intervals with EF drops
  if (m_ewmaDrops[0] > DROP_THRESHOLD)
  {
    m_consecutiveEfDropIntervals++;
  }
  else
  {
    m_consecutiveEfDropIntervals = 0;
  }
  
  // Only rebalance if drops persist across multiple intervals (stability)
  if (m_consecutiveEfDropIntervals >= HYSTERESIS_COUNT)
  {
    // === Cascading Donor Selection: BE → AF11 → AF41 ===
    // Priority: Steal from lowest-priority class first, cascade up if depleted
    uint32_t donorBand = 4;  // Invalid initially
    uint32_t donorAvailable = 0;
    const char* donorName = "none";
    
    // Try BE (band 3) first - lowest priority
    if (m_mqBytes[3] > MIN_STEAL_BYTES)
    {
      donorBand = 3;
      donorAvailable = m_mqBytes[3];
      donorName = "BE";
    }
    // Cascade to AF11 (band 2) if BE exhausted
    else if (m_mqBytes[2] > MIN_STEAL_BYTES)
    {
      donorBand = 2;
      donorAvailable = m_mqBytes[2];
      donorName = "AF11";
      NS_LOG_INFO("AdaptiveMQ: BE exhausted (" << m_mqBytes[3] << " bytes), cascading to AF11");
    }
    // Cascade to AF41 (band 1) as last resort
    else if (m_mqBytes[1] > MIN_STEAL_BYTES)
    {
      donorBand = 1;
      donorAvailable = m_mqBytes[1];
      donorName = "AF41";
      NS_LOG_INFO("AdaptiveMQ: BE+AF11 exhausted, cascading to AF41 (last resort)");
    }
    
    // Perform rebalance if we found a donor
    if (donorBand < 4 && donorAvailable > MIN_STEAL_BYTES)
    {
      // Steal bounded by MAX_STEAL_PERCENT of donor
      uint32_t maxSteal = std::max<uint32_t>(MIN_STEAL_BYTES, donorAvailable * MAX_STEAL_PERCENT / 100);
      uint32_t steal = std::min<uint32_t>(maxSteal, donorAvailable / 10);
      
      // Enforce min EF share
      uint32_t minEf = std::max<uint32_t>(1u, static_cast<uint32_t>(static_cast<double>(m_mqTotalBytes) * m_mqMinEfShare));
      uint32_t newEf = m_mqBytes[0] + steal;
      if (newEf < minEf) newEf = minEf;
      
      // Apply changes
      m_mqBytes[0] = newEf;
      m_mqBytes[donorBand] = (donorAvailable > steal) ? (donorAvailable - steal) : MIN_STEAL_BYTES;

      // Apply to queue objects - ensure new size >= current fill level
      for (uint32_t b = 0; b < 4; ++b)
      {
        if (GetNInternalQueues() > b && GetInternalQueue(b) != nullptr)
        {
          Ptr<Queue<QueueDiscItem>> q = GetInternalQueue(b);
          uint32_t currentBytes = q->GetCurrentSize().GetValue();
          uint32_t newSize = std::max<uint32_t>(m_mqBytes[b], currentBytes);
          m_mqBytes[b] = newSize;  // Update our record to match actual
          q->SetAttribute("MaxSize", QueueSizeValue(QueueSize(QueueSizeUnit::BYTES, newSize)));
        }
      }

      NS_LOG_INFO("AdaptiveRebalance (donor=" << donorName << ", hysteresis=" << m_consecutiveEfDropIntervals 
                  << "): ef=" << m_mqBytes[0] << " af41=" << m_mqBytes[1] 
                  << " af11=" << m_mqBytes[2] << " be=" << m_mqBytes[3]);
      
      // Reset hysteresis counter after action
      m_consecutiveEfDropIntervals = 0;
    }
    else
    {
      NS_LOG_WARN("AdaptiveMQ: All donor queues exhausted, cannot help EF");
    }
  }

  // reset drop counters for next interval (4 bands)
  std::fill(std::begin(m_dropped), std::end(m_dropped), 0);

  // reschedule
  m_rebalanceEvent = Simulator::Schedule(m_mqRebalanceInterval, &ClassfulTbfQueueDisc::AdaptiveRebalance, this);
}

uint32_t ClassfulTbfQueueDisc::ClassifyPacketToBand(Ptr<QueueDiscItem> item) const
{
  // DSCP-based classification (4-class DiffServ-compliant mapping)
  // Band 0: EF (DSCP 46) - Voice
  // Band 1: AF41 (DSCP 34) - Video  
  // Band 2: AF11 (DSCP 10) - Background UDP
  // Band 3: BE/DF (DSCP 0) - Bulk TCP
  Ptr<Ipv4QueueDiscItem> ipv4Item = DynamicCast<Ipv4QueueDiscItem>(item);
  if (ipv4Item)
  {
    Ipv4Header ipv4Header = ipv4Item->GetHeader();
    const uint8_t dscp = ipv4Header.GetDscp();
    if (dscp == 46) return 0; // EF (Voice)
    if (dscp == 34) return 1; // AF41 (Video)
    if (dscp == 10) return 2; // AF11 (Background UDP)
    if (dscp != 0) return 3;  // Non-zero DSCP defaults to BE
    
    // DSCP is 0 (DF/BE) - check if port fallback is enabled
    // For strict DiffServ experiments, disable fallback to ensure proper marking
    if (!g_enableDscpPortFallback)
    {
      return 3; // Strict mode: unmarked packets go to BE
    }
  }

  // Port-based fallback classification (optional, controlled by g_enableDscpPortFallback)
  const Address& addr = item->GetAddress();
  if (InetSocketAddress::IsMatchingType(addr))
  {
    InetSocketAddress inet = InetSocketAddress::ConvertFrom(addr);
    uint16_t port = inet.GetPort();
    if (port == VOICE_PORT) return 0; // Voice
    if (port == VIDEO_PORT) return 1; // Video
    if (port == BG_PORT) return 2;    // Background UDP
    if (port == BULK_PORT) return 3;  // Bulk TCP
  }

  // Final fallback: best-effort (band 3)
  return 3;
}

DataRate ClassfulTbfQueueDisc::GetBandRate(uint32_t b) const
{
  switch (b) {
    case 0: return m_efRate;    // Voice (EF)
    case 1: return m_afRate;    // Video (AF41)
    case 2: return m_af11Rate;  // Background UDP (AF11)
    default: return m_bgRate;   // Bulk TCP (BE)
  }
}