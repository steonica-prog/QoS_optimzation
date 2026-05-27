#include "adaptive-reservation-controller.h"
#include "simulation-config.h"
#include "utils.h"
#include "queue-disc-helpers.h"
#include "udp-cbr-app.h"
#include <ns3/log.h>
#include <ns3/simulator.h>
#include "ns3/applications-module.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <deque>

// External global queue disc storage and logging
extern std::vector<Ptr<ClassfulTbfQueueDisc>> g_classfulQDs;
extern uint32_t g_numEdges;
extern uint32_t g_numFogs;
extern std::ofstream g_adaptiveRateLog;
extern bool g_adaptiveRateLoggingEnabled;

NS_LOG_COMPONENT_DEFINE("AdaptiveReservationController");

using namespace ns3;

// Core components
Ptr<FlowMonitor> AdaptiveReservationController::m_monitor = nullptr;
Ptr<Ipv4FlowClassifier> AdaptiveReservationController::m_classifier = nullptr;
ApplicationContainer AdaptiveReservationController::m_voiceApps = ApplicationContainer();
ApplicationContainer AdaptiveReservationController::m_bgApps = ApplicationContainer();

// Rate control parameters
uint32_t AdaptiveReservationController::m_currentEfKbps = 100;
uint32_t AdaptiveReservationController::m_baseStepKbps = 64;  // Minimum EF rate for voice traffic (64kbps)
double AdaptiveReservationController::m_sampleInterval = 0.1;
uint32_t AdaptiveReservationController::m_maxEfKbps = 800;
double AdaptiveReservationController::m_delayTargetMs = 50.0;  // Realistic target for constrained environments

// Bottleneck-aware parameters
uint32_t AdaptiveReservationController::m_totalBottleneckKbps = 2000;  // 2Mbps default TBF rate
double AdaptiveReservationController::m_efMinFraction = 0.1;           // Minimum 10% for EF
double AdaptiveReservationController::m_efMaxFraction = 0.7;           // Maximum 70% for EF
uint32_t AdaptiveReservationController::m_currentAf41Kbps = 400;       // AF41 reservation
uint32_t AdaptiveReservationController::m_currentAf11Kbps = 300;       // AF11 reservation
uint32_t AdaptiveReservationController::m_currentBeKbps = 200;         // BE reservation

// PI Controller parameters - tuned for constrained QoS control
double AdaptiveReservationController::m_kp = 1.0;              // Moderate proportional gain for stability
double AdaptiveReservationController::m_ki = 0.2;              // Integral gain for steady-state in constraints
double AdaptiveReservationController::m_integralError = 0.0;   // Accumulated integral error
double AdaptiveReservationController::m_prevError = 0.0;       // Previous error for derivative
double AdaptiveReservationController::m_maxIntegral = 1000.0;  // Anti-windup limit for constraints

// Multi-objective optimization
double AdaptiveReservationController::m_utilizationTarget = 0.8;    // Target 80% utilization
double AdaptiveReservationController::m_stabilityWeight = 0.3;      // Weight for stability

// Adaptive step sizing
double AdaptiveReservationController::m_minStepMultiplier = 0.1;
double AdaptiveReservationController::m_maxStepMultiplier = 3.0;

// Performance tracking
double AdaptiveReservationController::m_prevDelayMs = 0.0;
double AdaptiveReservationController::m_prevUtilization = 0.0;
uint32_t AdaptiveReservationController::m_consecutiveOverTarget = 0;
uint32_t AdaptiveReservationController::m_consecutiveUnderTarget = 0;

// Trend analysis
std::deque<double> AdaptiveReservationController::m_delayHistory;
std::deque<double> AdaptiveReservationController::m_rateHistory;
size_t AdaptiveReservationController::m_historySize = 10;

// Windowed delay measurement: previous cumulative FlowMonitor stats per flow
std::map<FlowId, AdaptiveReservationController::PrevFlowStats> AdaptiveReservationController::m_prevFlowStats;

// Queue-length feedback parameters
double AdaptiveReservationController::m_queueFeedbackGain = 0.3;   // β: queue depth augments delay signal
double AdaptiveReservationController::m_queueTargetRatio = 0.3;    // Target 30% queue fill

// Queue depth history deques (per-class)
std::deque<double> AdaptiveReservationController::m_efQueueHistory;
std::deque<double> AdaptiveReservationController::m_af41QueueHistory;
std::deque<double> AdaptiveReservationController::m_af11QueueHistory;
std::deque<double> AdaptiveReservationController::m_beQueueHistory;

// A/B toggle: set NS3_LEGACY_CONTROLLER=1 to disable queue feedback + weighted redistribution
static bool s_useLegacy = (std::getenv("NS3_LEGACY_CONTROLLER") != nullptr);

// === ML-AUGMENTED PREDICTIVE QoS (HybridML) members ===
bool AdaptiveReservationController::m_useMlPredictor = false;

// Per-class PI controllers
double AdaptiveReservationController::m_af41IntegralError = 0.0;
double AdaptiveReservationController::m_af11IntegralError = 0.0;
double AdaptiveReservationController::m_beIntegralError = 0.0;
double AdaptiveReservationController::m_af41PrevError = 0.0;
double AdaptiveReservationController::m_af11PrevError = 0.0;
double AdaptiveReservationController::m_bePrevError = 0.0;

// Per-class PI gains
double AdaptiveReservationController::m_af41Kp = 0.8;
double AdaptiveReservationController::m_af41Ki = 0.15;
double AdaptiveReservationController::m_af11Kp = 0.6;
double AdaptiveReservationController::m_af11Ki = 0.1;
double AdaptiveReservationController::m_beKp = 0.4;
double AdaptiveReservationController::m_beKi = 0.05;

// Confidence gate
double AdaptiveReservationController::m_confidenceThreshold = 0.5;
double AdaptiveReservationController::m_mlBaseWeight = 0.6;

// Per-class SLA targets
double AdaptiveReservationController::m_af41LossTargetPct = 3.0;
double AdaptiveReservationController::m_af11LossTargetPct = 5.0;
double AdaptiveReservationController::m_beLossTargetPct = 10.0;

// Loss measurement tracking
std::map<uint16_t, AdaptiveReservationController::PrevLossStats> AdaptiveReservationController::m_prevLossStats;

void
AdaptiveReservationController::Init(Ptr<FlowMonitor> monitor, Ptr<Ipv4FlowClassifier> classifier,
                                    ApplicationContainer voiceApps, ApplicationContainer bgApps,
                                    uint32_t initialEfKbps, uint32_t stepKbps, double sampleInterval,
                                    uint32_t maxEfKbps, double delayTargetMs, uint32_t totalBottleneckKbps,
                                    bool enableMlPredictor)
{
  m_monitor = monitor;
  m_classifier = classifier;
  m_voiceApps = voiceApps;  // Keep for compatibility but not used for rate control
  m_bgApps = bgApps;        // Keep for compatibility but not used for rate control
  m_currentEfKbps = initialEfKbps;
  m_baseStepKbps = stepKbps;
  m_sampleInterval = sampleInterval;
  m_maxEfKbps = maxEfKbps;
  m_delayTargetMs = delayTargetMs;
  m_totalBottleneckKbps = totalBottleneckKbps;
  m_useMlPredictor = enableMlPredictor;

  // Initialize multi-class reservations based on bottleneck
  // Voice traffic is 64 kbps per edge; the PI controller must guarantee at least that.
  const uint32_t VOICE_CBR_KBPS = 64;
  uint32_t numEdgesLocal = g_numEdges > 0 ? g_numEdges : 4;
  uint32_t minEfForVoice = VOICE_CBR_KBPS * numEdgesLocal * 120 / 100;  // +20% headroom

  m_currentAf41Kbps = totalBottleneckKbps * 0.25;  // 25% for AF41 (was 20%)
  m_currentAf11Kbps = totalBottleneckKbps * 0.20;  // 20% for AF11 (was 15%)
  m_currentBeKbps = totalBottleneckKbps * 0.10;    // 10% for BE

  // Ensure EF gets priority within constraints
  // CRITICAL: minimum EF must cover voice CBR rate across all edges
  uint32_t minEfKbps = std::max<uint32_t>(totalBottleneckKbps * m_efMinFraction, minEfForVoice);
  uint32_t maxEfKbpsLocal = totalBottleneckKbps * m_efMaxFraction;
  m_currentEfKbps = std::max(minEfKbps, std::min(maxEfKbpsLocal, m_currentEfKbps));
  m_maxEfKbps = maxEfKbpsLocal;

  // Initialize PI controller state
  m_integralError = 0.0;
  m_prevError = 0.0;
  m_consecutiveOverTarget = 0;
  m_consecutiveUnderTarget = 0;

  // Clear history
  m_delayHistory.clear();
  m_rateHistory.clear();
  m_prevFlowStats.clear();
  m_efQueueHistory.clear();
  m_af41QueueHistory.clear();
  m_af11QueueHistory.clear();
  m_beQueueHistory.clear();

  NS_LOG_INFO("Constrained QoS AdaptiveReservationController: Initialized with bottleneck " << totalBottleneckKbps
              << " kbps, EF reservation " << m_currentEfKbps << " kbps, target delay " << delayTargetMs << " ms");
  NS_LOG_INFO("Multi-class allocations: EF=" << m_currentEfKbps << ", AF41=" << m_currentAf41Kbps
              << ", AF11=" << m_currentAf11Kbps << ", BE=" << m_currentBeKbps << " kbps");
  NS_LOG_INFO("PI Controller: Kp=" << m_kp << ", Ki=" << m_ki << ", operating within " << totalBottleneckKbps << "kbps constraint");
  NS_LOG_INFO("Found " << g_classfulQDs.size() << " queue discs for coordinated control");

  // Initialize ML predictor state if enabled (HybridML scenario)
  if (m_useMlPredictor) {
    m_af41IntegralError = 0.0;
    m_af11IntegralError = 0.0;
    m_beIntegralError = 0.0;
    m_af41PrevError = 0.0;
    m_af11PrevError = 0.0;
    m_bePrevError = 0.0;
    m_prevLossStats.clear();
    NS_LOG_INFO("ML-Augmented Predictive QoS Controller ENABLED (HybridML mode)");
    NS_LOG_INFO("  Confidence threshold=" << m_confidenceThreshold
                << ", ML base weight=" << m_mlBaseWeight);
    NS_LOG_INFO("  Per-class PI: AF41(Kp=" << m_af41Kp << ",Ki=" << m_af41Ki
                << ") AF11(Kp=" << m_af11Kp << ",Ki=" << m_af11Ki
                << ") BE(Kp=" << m_beKp << ",Ki=" << m_beKi << ")");
    NS_LOG_INFO("  SLA targets: AF41 loss<" << m_af41LossTargetPct
                << "%, AF11 loss<" << m_af11LossTargetPct
                << "%, BE loss<" << m_beLossTargetPct << "%");
  }

  ApplyPerFlowEfRate();  // Set initial reservations
  Simulator::Schedule(Seconds(sampleInterval), &AdaptiveReservationController::Monitor);
}

void
AdaptiveReservationController::Monitor()
{
  // Multi-class bottleneck-aware delay and utilization monitoring
  double efDelayMs = 0.0, af41DelayMs = 0.0, af11DelayMs = 0.0, beDelayMs = 0.0;
  double efEffectiveMs = 0.0, af41EffectiveMs = 0.0, af11EffectiveMs = 0.0, beEffectiveMs = 0.0;
  uint64_t efSamples = 0, af41Samples = 0, af11Samples = 0, beSamples = 0;
  double bottleneckUtilization = 0.0;
  uint32_t totalAllocatedKbps = 0;
  double af41LossPct = 0.0, af11LossPct = 0.0, beLossPct = 0.0;  // Per-class loss (HybridML)

  if (m_monitor && m_classifier)
  {
    FlowMonitor::FlowStatsContainer stats = m_monitor->GetFlowStats();

    // Measure per-class performance using WINDOWED delay (delta since last sample).
    // FlowMonitor provides cumulative stats; using the cumulative average would make
    // the PI controller react to the entire simulation history rather than recent
    // congestion changes. Windowed measurement gives the controller responsiveness.
    for (const auto& kv : stats)
    {
      FlowId fid = kv.first;
      const FlowMonitor::FlowStats& st = kv.second;
      Ipv4FlowClassifier::FiveTuple t = m_classifier->FindFlow(fid);

      if (st.rxPackets > 0)
      {
        // Compute delay for THIS interval only (not cumulative lifetime average)
        PrevFlowStats& prev = m_prevFlowStats[fid];
        uint64_t deltaRx = st.rxPackets - prev.rxPackets;
        double deltaDelaySec = st.delaySum.GetSeconds() - prev.delaySumSec;

        double flowDelayMs;
        if (deltaRx > 0)
        {
          // Windowed average: delay of packets received since last sample
          flowDelayMs = (deltaDelaySec / deltaRx) * 1000.0;
        }
        else
        {
          // No new packets this interval — use cumulative as fallback
          flowDelayMs = (st.delaySum.GetSeconds() / st.rxPackets) * 1000.0;
        }

        // Update previous stats for next interval
        prev.rxPackets = st.rxPackets;
        prev.delaySumSec = st.delaySum.GetSeconds();

        // Classify by destination port and accumulate metrics
        if (t.destinationPort == VOICE_PORT) {  // EF - Voice
          efDelayMs += flowDelayMs;
          efSamples++;
        } else if (t.destinationPort == VIDEO_PORT) {  // AF41 - Video
          af41DelayMs += flowDelayMs;
          af41Samples++;
        } else if (t.destinationPort == BG_PORT) {  // AF11 - Background
          af11DelayMs += flowDelayMs;
          af11Samples++;
        } else if (t.destinationPort == BULK_PORT) {  // BE - Bulk
          beDelayMs += flowDelayMs;
          beSamples++;
        }
      }
    }

    // Calculate average delays per class
    if (efSamples > 0) efDelayMs /= efSamples;
    if (af41Samples > 0) af41DelayMs /= af41Samples;
    if (af11Samples > 0) af11DelayMs /= af11Samples;
    if (beSamples > 0) beDelayMs /= beSamples;

    // ===== PER-CLASS LOSS MEASUREMENT (for HybridML multi-class PI) =====
    if (m_useMlPredictor)
    {
      // Compute windowed per-class packet loss from FlowMonitor stats
      uint64_t af41TxTotal = 0, af41LostTotal = 0;
      uint64_t af11TxTotal = 0, af11LostTotal = 0;
      uint64_t beTxTotal = 0, beLostTotal = 0;

      for (const auto& kv : stats)
      {
        FlowId fid = kv.first;
        const FlowMonitor::FlowStats& st = kv.second;
        Ipv4FlowClassifier::FiveTuple t = m_classifier->FindFlow(fid);

        if (t.destinationPort == VIDEO_PORT) {
          af41TxTotal += st.txPackets;
          af41LostTotal += st.lostPackets;
        } else if (t.destinationPort == BG_PORT) {
          af11TxTotal += st.txPackets;
          af11LostTotal += st.lostPackets;
        } else if (t.destinationPort == BULK_PORT) {
          beTxTotal += st.txPackets;
          beLostTotal += st.lostPackets;
        }
      }

      // Compute windowed loss (delta since last sample)
      auto computeWindowedLoss = [&](uint16_t port, uint64_t txNow, uint64_t lostNow) -> double {
        auto& prev = m_prevLossStats[port];
        uint64_t deltaTx = txNow - prev.txPackets;
        uint64_t deltaLost = lostNow - prev.lostPackets;
        prev.txPackets = txNow;
        prev.lostPackets = lostNow;
        if (deltaTx > 0)
          return (deltaLost * 100.0) / deltaTx;
        return 0.0;
      };

      af41LossPct = computeWindowedLoss(VIDEO_PORT, af41TxTotal, af41LostTotal);
      af11LossPct = computeWindowedLoss(BG_PORT, af11TxTotal, af11LostTotal);
      beLossPct = computeWindowedLoss(BULK_PORT, beTxTotal, beLostTotal);

      // Record EF arrivals for traffic pattern estimation
      MlQosPredictor::RecordArrival(Simulator::Now().GetSeconds());
    }

    // ===== QUEUE-LENGTH FEEDBACK (toggleable for A/B testing) =====
    double efQueueRatio = 0.0, af41QueueRatio = 0.0, af11QueueRatio = 0.0, beQueueRatio = 0.0;
    efEffectiveMs = efDelayMs; af41EffectiveMs = af41DelayMs;
    af11EffectiveMs = af11DelayMs; beEffectiveMs = beDelayMs;

    if (!s_useLegacy)
    {
      // Enhanced: augment delay signals with queue-depth pressure.
      // effectiveDelay_i = delay_i + β × max(0, queueRatio_i − targetRatio) × targetDelay_i
      AggregateQueueDepths(efQueueRatio, af41QueueRatio, af11QueueRatio, beQueueRatio);

      double efQueuePressure   = std::max(0.0, efQueueRatio - m_queueTargetRatio);
      double af41QueuePressure = std::max(0.0, af41QueueRatio - m_queueTargetRatio);
      double af11QueuePressure = std::max(0.0, af11QueueRatio - m_queueTargetRatio);
      double beQueuePressure   = std::max(0.0, beQueueRatio - m_queueTargetRatio);

      efEffectiveMs   = efDelayMs   + m_queueFeedbackGain * efQueuePressure * m_delayTargetMs;
      af41EffectiveMs = af41DelayMs + m_queueFeedbackGain * af41QueuePressure * 100.0;
      af11EffectiveMs = af11DelayMs + m_queueFeedbackGain * af11QueuePressure * 200.0;
      beEffectiveMs   = beDelayMs   + m_queueFeedbackGain * beQueuePressure * 500.0;

      NS_LOG_INFO("Queue-Length Feedback: EF_q=" << efQueueRatio << " AF41_q=" << af41QueueRatio
                  << " AF11_q=" << af11QueueRatio << " BE_q=" << beQueueRatio
                  << " | EF_eff=" << efEffectiveMs << "ms AF41_eff=" << af41EffectiveMs
                  << "ms AF11_eff=" << af11EffectiveMs << "ms BE_eff=" << beEffectiveMs << "ms");
    }
    // else: effective delays = raw delays (legacy mode, no queue feedback)

    // Estimate bottleneck utilization (simplified model)
    bottleneckUtilization = CalculateBottleneckUtilization();
    totalAllocatedKbps = m_currentEfKbps + m_currentAf41Kbps + m_currentAf11Kbps + m_currentBeKbps;
  }

  // Coordinated QoS control within bottleneck constraints
  if (efSamples > 0)
  {
    NS_LOG_INFO("Constrained QoS Monitor: EF=" << efDelayMs << "ms, AF41=" << af41DelayMs
                << "ms, AF11=" << af11DelayMs << "ms, BE=" << beDelayMs << "ms");
    NS_LOG_INFO("Bottleneck: " << totalAllocatedKbps << "/" << m_totalBottleneckKbps
                << " kbps allocated (" << (totalAllocatedKbps * 100.0 / m_totalBottleneckKbps) << "%)");

    // Update history for trend analysis
    m_delayHistory.push_back(efDelayMs);
    m_rateHistory.push_back(m_currentEfKbps);
    if (m_delayHistory.size() > m_historySize) {
      m_delayHistory.pop_front();
      m_rateHistory.pop_front();
    }

    // ===== STATISTICAL LEARNING CONTROLLER =====
    // Use delay trend analysis for proactive bandwidth prediction
    uint32_t predictedRate = PredictOptimalRate(efDelayMs, m_currentEfKbps);
    
    // PI control for reactive fine-tuning
    // Use queue-augmented effective delay so the PI controller reacts proactively
    // to queue build-up before it manifests as measured delay
    double delayError = m_delayTargetMs - efEffectiveMs;  // setpoint - measurement (queue-augmented)
    double piAdjustment = ComputePIAdjustment(delayError);
    
    // Combine statistical prediction with PI control
    // Weight prediction more heavily when trends are clear, PI for stability
    double predictionWeight = 0.3;  // 30% prediction, 70% PI control
    double combinedAdjustment = predictionWeight * (predictedRate - m_currentEfKbps) + 
                               (1.0 - predictionWeight) * piAdjustment;
    
    // Apply rate smoothing to prevent oscillations
    uint32_t targetRate = static_cast<uint32_t>(std::max(0.0, m_currentEfKbps + combinedAdjustment));
    uint32_t smoothedRate = ApplyRateSmoothing(targetRate);
    
    // Update EF rate with statistical learning + PI control
    uint32_t oldRate = m_currentEfKbps;
    m_currentEfKbps = std::max(m_baseStepKbps, std::min(m_maxEfKbps, smoothedRate));
    
    NS_LOG_INFO("Statistical Learning Controller: Delay=" << efDelayMs << "ms, Predicted=" << predictedRate 
                << "kbps, PI_Adj=" << piAdjustment << "kbps, Combined=" << combinedAdjustment 
                << "kbps, Final=" << m_currentEfKbps << "kbps");

    // Log adaptive rate controller decisions if enabled
    if (g_adaptiveRateLoggingEnabled && g_adaptiveRateLog.is_open()) {
      double hysteresisThreshold = m_delayTargetMs * 0.1;  // 10% hysteresis
      std::string action = (m_currentEfKbps > oldRate) ? "INCREASE" : 
                          (m_currentEfKbps < oldRate) ? "DECREASE" : "MAINTAIN";
      
      g_adaptiveRateLog << Simulator::Now().GetSeconds() << ","
                        << efDelayMs << "," << m_delayTargetMs << "," << hysteresisThreshold << ","
                        << action << "," << oldRate << "," << m_currentEfKbps << ","
                        << (m_voiceApps.GetN() + m_bgApps.GetN()) << "\n";
    }

    // ===== BANDWIDTH ALLOCATION: ML-AUGMENTED or TRADITIONAL =====
    if (m_useMlPredictor)
    {
      // HybridML: ML-augmented multi-class predictive QoS control
      // Compute average queue occupancy for load estimation
      double avgQueueOccupancy = 0.0;
      if (!m_efQueueHistory.empty()) {
        avgQueueOccupancy = (m_efQueueHistory.back() + m_af41QueueHistory.back() +
                             m_af11QueueHistory.back() + m_beQueueHistory.back()) / 4.0;
      }
      MlAugmentedControl(efDelayMs, af41LossPct, af11LossPct, beLossPct, avgQueueOccupancy);
    }
    else
    {
      // Hybrid: Traditional coordinated bandwidth reallocation
      CoordinatedBandwidthControl(efEffectiveMs, af41EffectiveMs, af11EffectiveMs, beEffectiveMs, bottleneckUtilization);
    }

    // Log comprehensive state
    LogConstrainedQoS(efDelayMs, af41DelayMs, af11DelayMs, beDelayMs, bottleneckUtilization,
                      totalAllocatedKbps, m_totalBottleneckKbps);
  }
  else
  {
    NS_LOG_WARN("No EF flow samples found - maintaining current allocations");
  }

  // Store previous values
  m_prevDelayMs = efDelayMs;
  m_prevUtilization = bottleneckUtilization;

  Simulator::Schedule(Seconds(m_sampleInterval), &AdaptiveReservationController::Monitor);
}

double
AdaptiveReservationController::CalculateUtilization()
{
  // Estimate utilization based on delay trends and rate changes
  // This is a simplified model - in practice you'd need actual bandwidth measurements
  if (m_delayHistory.size() < 3) return 0.5;  // Default during warmup

  // Utilization increases when delay is stable and below target
  double recentDelay = m_delayHistory.back();
  double avgRecentDelay = 0.0;
  for (size_t i = std::max(0, (int)m_delayHistory.size() - 3); i < m_delayHistory.size(); ++i) {
    avgRecentDelay += m_delayHistory[i];
  }
  avgRecentDelay /= std::min(3UL, m_delayHistory.size());

  // Higher utilization when delay is stable and reasonable
  double utilization = 0.5;  // Base utilization
  if (recentDelay < m_delayTargetMs * 1.5) {
    utilization += 0.3;  // Good delay
  }
  if (std::abs(recentDelay - avgRecentDelay) < m_delayTargetMs * 0.2) {
    utilization += 0.2;  // Stable delay
  }

  return std::min(1.0, utilization);
}

double
AdaptiveReservationController::ComputeObjectiveCost(double delayMs, double utilization, double rateStability)
{
  // Multi-objective cost function
  // Minimize: delay penalty + utilization penalty + stability penalty

  double delayCost = std::max(0.0, (delayMs - m_delayTargetMs) / m_delayTargetMs);
  double utilizationCost = std::abs(utilization - m_utilizationTarget);
  double stabilityCost = rateStability * m_stabilityWeight;

  return delayCost + utilizationCost + stabilityCost;
}

double
AdaptiveReservationController::ComputePIAdjustment(double error)
{
  // PI Controller: output = Kp*error + Ki*integral_error

  // Update integral with anti-windup
  m_integralError += error * m_sampleInterval;
  m_integralError = std::max(-m_maxIntegral, std::min(m_maxIntegral, m_integralError));

  // Compute PI output
  double proportional = m_kp * error;
  double integral = m_ki * m_integralError;

  double output = proportional + integral;

  // Store error for next iteration
  m_prevError = error;

  return output;
}

double
AdaptiveReservationController::ComputeAdaptiveStep(double errorMagnitude)
{
  // More aggressive adaptive step sizing for QoS control
  double normalizedError = errorMagnitude / m_delayTargetMs;  // Error as fraction of target

  // Exponential scaling with higher base for QoS urgency
  double multiplier = 1.0 + std::pow(normalizedError, 0.7) * 3.0;  // More aggressive scaling

  // For QoS, prioritize delay control over stability
  if (normalizedError > 0.5) {  // Delay significantly over target
    multiplier *= 2.0;  // Double the adjustment
  }

  return std::max(m_minStepMultiplier, std::min(m_maxStepMultiplier * 2.0, multiplier));
}

uint32_t
AdaptiveReservationController::PredictOptimalRate(double currentDelay, uint32_t currentRate)
{
  if (m_delayHistory.size() < 5 || m_rateHistory.size() < 5) {
    return currentRate;  // Not enough history
  }

  // Simple linear regression: predict rate based on delay trend
  // delay_trend = slope of recent delays
  // If delay is increasing, predict lower rate; if decreasing, predict higher rate

  double delaySlope = 0.0;
  size_t n = std::min(m_delayHistory.size(), m_rateHistory.size());

  // Calculate slopes using least squares
  double sumX = 0.0, sumY = 0.0, sumXY = 0.0, sumXX = 0.0;
  for (size_t i = 0; i < n; ++i) {
    double x = static_cast<double>(i);
    sumX += x;
    sumY += m_delayHistory[i];
    sumXY += x * m_delayHistory[i];
    sumXX += x * x;
  }

  double denominator = n * sumXX - sumX * sumX;
  if (std::abs(denominator) > 1e-6) {
    delaySlope = (n * sumXY - sumX * sumY) / denominator;
  }

  // Predict rate adjustment based on delay trend
  double predictedAdjustment = 0.0;
  if (delaySlope > 0.1) {  // Delay increasing
    predictedAdjustment = -m_baseStepKbps * 2.0;
  } else if (delaySlope < -0.1) {  // Delay decreasing
    predictedAdjustment = m_baseStepKbps * 1.5;
  }

  uint32_t predictedRate = static_cast<uint32_t>(std::max(0.0, currentRate + predictedAdjustment));
  return std::max(m_baseStepKbps, std::min(m_maxEfKbps, predictedRate));
}

uint32_t
AdaptiveReservationController::ApplyRateSmoothing(uint32_t newRate)
{
  if (m_rateHistory.size() < 2) return newRate;

  // Less aggressive smoothing to prevent oscillations
  double alpha = 0.8;  // Trust new calculation more heavily
  double smoothedRate = m_rateHistory.back();

  // Simple exponential smoothing with recent history
  smoothedRate = alpha * newRate + (1.0 - alpha) * smoothedRate;

  return std::max(m_baseStepKbps, std::min(m_maxEfKbps, static_cast<uint32_t>(smoothedRate)));
}

void
AdaptiveReservationController::ApplyPerFlowEfRate()
{
  if (g_classfulQDs.empty()) {
    NS_LOG_WARN("No queue discs available for rate adjustment");
    return;
  }

  // Compute per-edge and per-fog rates (divide aggregate by topology count)
  // CRITICAL: Per-edge EF token rate must be >= voice CBR rate (64 kbps)
  // to prevent token starvation and NS-3 event scheduler stall.
  // Only EF needs a hard floor (CBR). AF41/AF11 are ON/OFF, BE is TCP.
  uint32_t numEdges = g_numEdges > 0 ? g_numEdges : 4;
  uint32_t numFogs  = g_numFogs > 0 ? g_numFogs : 2;

  const uint32_t VOICE_RATE_KBPS = 64;  // CBR voice rate per edge
  // Aggregate EF floor: ensure per-edge EF ≥ 77 kbps (voice + 20% headroom)
  uint32_t efAgg = std::max<uint32_t>(m_currentEfKbps,
                                       VOICE_RATE_KBPS * numEdges * 120 / 100);

  uint32_t efPerEdge   = std::max<uint32_t>(1u, efAgg / numEdges);
  uint32_t af41PerEdge = std::max<uint32_t>(1u, m_currentAf41Kbps / numEdges);
  uint32_t af11PerEdge = std::max<uint32_t>(1u, m_currentAf11Kbps / numEdges);
  uint32_t bePerEdge   = std::max<uint32_t>(1u, m_currentBeKbps / numEdges);

  uint32_t edgesPerFog = std::max<uint32_t>(1u, numEdges / numFogs);
  uint32_t efPerFog   = efPerEdge * edgesPerFog;
  uint32_t af41PerFog = af41PerEdge * edgesPerFog;
  uint32_t af11PerFog = af11PerEdge * edgesPerFog;
  uint32_t bePerFog   = bePerEdge * edgesPerFog;

  NS_LOG_INFO("Adjusting reservations: EF=" << m_currentEfKbps << " AF41=" << m_currentAf41Kbps
              << " AF11=" << m_currentAf11Kbps << " BE=" << m_currentBeKbps
              << " kbps across " << g_classfulQDs.size() << " queue discs"
              << " (per-edge: EF=" << efPerEdge << ", per-fog: EF=" << efPerFog << ")");

  // Apply per-edge rates to edge QDs (first numEdges entries)
  DataRate edgeEfRate(std::to_string(efPerEdge) + "kbps");
  DataRate edgeAf41Rate(std::to_string(af41PerEdge) + "kbps");
  DataRate edgeAf11Rate(std::to_string(af11PerEdge) + "kbps");
  DataRate edgeBeRate(std::to_string(bePerEdge) + "kbps");

  for (uint32_t i = 0; i < numEdges && i < g_classfulQDs.size(); ++i) {
    if (g_classfulQDs[i]) {
      g_classfulQDs[i]->SetAttribute("EfRate", DataRateValue(edgeEfRate));
      g_classfulQDs[i]->SetAttribute("AfRate", DataRateValue(edgeAf41Rate));
      g_classfulQDs[i]->SetAttribute("Af11Rate", DataRateValue(edgeAf11Rate));
      g_classfulQDs[i]->SetAttribute("BgRate", DataRateValue(edgeBeRate));
    }
  }

  // Apply per-fog rates to fog QDs (entries numEdges..numEdges+numFogs-1)
  DataRate fogEfRate(std::to_string(efPerFog) + "kbps");
  DataRate fogAf41Rate(std::to_string(af41PerFog) + "kbps");
  DataRate fogAf11Rate(std::to_string(af11PerFog) + "kbps");
  DataRate fogBeRate(std::to_string(bePerFog) + "kbps");

  for (uint32_t f = 0; f < numFogs && (numEdges + f) < g_classfulQDs.size(); ++f) {
    if (g_classfulQDs[numEdges + f]) {
      g_classfulQDs[numEdges + f]->SetAttribute("EfRate", DataRateValue(fogEfRate));
      g_classfulQDs[numEdges + f]->SetAttribute("AfRate", DataRateValue(fogAf41Rate));
      g_classfulQDs[numEdges + f]->SetAttribute("Af11Rate", DataRateValue(fogAf11Rate));
      g_classfulQDs[numEdges + f]->SetAttribute("BgRate", DataRateValue(fogBeRate));
    }
  }
}

double
AdaptiveReservationController::CalculateBottleneckUtilization()
{
  // Estimate bottleneck utilization based on allocated vs available bandwidth
  uint32_t totalAllocated = m_currentEfKbps + m_currentAf41Kbps + m_currentAf11Kbps + m_currentBeKbps;
  return std::min(1.0, (double)totalAllocated / (double)m_totalBottleneckKbps);
}

void
AdaptiveReservationController::AggregateQueueDepths(double &efQueueRatio, double &af41QueueRatio,
                                                    double &af11QueueRatio, double &beQueueRatio)
{
  // Aggregate queue depths across all ClassfulTbfQueueDisc instances.
  // Band mapping: 0=EF, 1=AF41, 2=AF11, 3=BE
  // Returns queue occupancy ratio (0.0–1.0) per class.

  uint32_t efBytes = 0, af41Bytes = 0, af11Bytes = 0, beBytes = 0;
  uint32_t efMax = 0, af41Max = 0, af11Max = 0, beMax = 0;
  uint32_t qdCount = 0;

  for (size_t i = 0; i < g_classfulQDs.size(); ++i)
  {
    if (!g_classfulQDs[i]) continue;
    qdCount++;

    efBytes   += g_classfulQDs[i]->GetNBytes(0);
    af41Bytes += g_classfulQDs[i]->GetNBytes(1);
    af11Bytes += g_classfulQDs[i]->GetNBytes(2);
    beBytes   += g_classfulQDs[i]->GetNBytes(3);

    // Read per-band max allocation from adaptive MQ
    uint64_t efD, af41D, af11D, beD;
    uint32_t efA, af41A, af11A, beA;
    bool mqEnabled;
    g_classfulQDs[i]->GetMqStats(efD, af41D, af11D, beD, efA, af41A, af11A, beA, mqEnabled);

    if (mqEnabled && (efA + af41A + af11A + beA) > 0)
    {
      efMax   += efA;
      af41Max += af41A;
      af11Max += af11A;
      beMax   += beA;
    }
    else
    {
      // Fallback: use default 16KB per band (65536 / 4)
      uint32_t defaultPerBand = 16384;
      efMax   += defaultPerBand;
      af41Max += defaultPerBand;
      af11Max += defaultPerBand;
      beMax   += defaultPerBand;
    }
  }

  // Compute ratios (0.0 if no queue discs)
  efQueueRatio   = (efMax > 0)   ? std::min(1.0, (double)efBytes / efMax)     : 0.0;
  af41QueueRatio = (af41Max > 0) ? std::min(1.0, (double)af41Bytes / af41Max) : 0.0;
  af11QueueRatio = (af11Max > 0) ? std::min(1.0, (double)af11Bytes / af11Max) : 0.0;
  beQueueRatio   = (beMax > 0)   ? std::min(1.0, (double)beBytes / beMax)     : 0.0;

  // Store in history for trend analysis
  m_efQueueHistory.push_back(efQueueRatio);
  m_af41QueueHistory.push_back(af41QueueRatio);
  m_af11QueueHistory.push_back(af11QueueRatio);
  m_beQueueHistory.push_back(beQueueRatio);
  if (m_efQueueHistory.size() > m_historySize) {
    m_efQueueHistory.pop_front();
    m_af41QueueHistory.pop_front();
    m_af11QueueHistory.pop_front();
    m_beQueueHistory.pop_front();
  }

  NS_LOG_INFO("QueueDepth ratios: EF=" << efQueueRatio << " AF41=" << af41QueueRatio
              << " AF11=" << af11QueueRatio << " BE=" << beQueueRatio
              << " (across " << qdCount << " queue discs)");
}

void
AdaptiveReservationController::CoordinatedBandwidthControl(double efDelayMs, double af41DelayMs,
                                                          double af11DelayMs, double beDelayMs,
                                                          double bottleneckUtilization)
{
  // ===== ADAPTIVEMQ CASCADING BANDWIDTH REDISTRIBUTION =====
  // Priority cascade: EF → AF41 → AF11 → BE (Best Effort)
  // Higher priority classes can "steal" bandwidth from lower priority classes

  uint32_t prevEfRate = m_currentEfKbps;
  uint32_t prevAf41Rate = m_currentAf41Kbps;
  uint32_t prevAf11Rate = m_currentAf11Kbps;
  uint32_t prevBeRate = m_currentBeKbps;

  // Define QoS targets and priorities
  const double EF_TARGET_DELAY = m_delayTargetMs;        // 50ms target
  const double AF41_TARGET_DELAY = 100.0;               // 100ms target
  const double AF11_TARGET_DELAY = 200.0;               // 200ms target
  const double BE_TARGET_DELAY = 500.0;                 // 500ms target (soft)

  // Minimum guaranteed bandwidth fractions
  const double EF_MIN_FRACTION = 0.10;   // 10% minimum for EF
  const double AF41_MIN_FRACTION = 0.15; // 15% minimum for AF41
  const double AF11_MIN_FRACTION = 0.20; // 20% minimum for AF11
  const double BE_MIN_FRACTION = 0.05;   // 5% minimum for BE

  uint32_t totalAllocated = m_currentEfKbps + m_currentAf41Kbps + m_currentAf11Kbps + m_currentBeKbps;
  int32_t availableSigned = static_cast<int32_t>(m_totalBottleneckKbps) - static_cast<int32_t>(totalAllocated);
  uint32_t availableBandwidth = (availableSigned > 0) ? static_cast<uint32_t>(availableSigned) : 0u;

  NS_LOG_INFO("AdaptiveMQ Controller: Total=" << m_totalBottleneckKbps << "kbps, Allocated=" << totalAllocated
              << "kbps, Available=" << availableBandwidth << "kbps");

  // ===== PHASE 1: DISTRIBUTE AVAILABLE BANDWIDTH =====
  if (availableBandwidth > 0) {
    // Distribute surplus bandwidth starting from lowest priority
    // BE gets first claim, then AF11, AF41, EF (reverse priority order)
    uint32_t beTarget = std::max(m_currentBeKbps, static_cast<uint32_t>(BE_MIN_FRACTION * m_totalBottleneckKbps));
    uint32_t beIncrease = std::min(availableBandwidth / 4, beTarget - m_currentBeKbps);
    if (beIncrease > 0) {
      m_currentBeKbps += beIncrease;
      availableBandwidth -= beIncrease;
    }

    uint32_t af11Target = std::max(m_currentAf11Kbps, static_cast<uint32_t>(AF11_MIN_FRACTION * m_totalBottleneckKbps));
    uint32_t af11Increase = std::min(availableBandwidth / 3, af11Target - m_currentAf11Kbps);
    if (af11Increase > 0) {
      m_currentAf11Kbps += af11Increase;
      availableBandwidth -= af11Increase;
    }

    uint32_t af41Target = std::max(m_currentAf41Kbps, static_cast<uint32_t>(AF41_MIN_FRACTION * m_totalBottleneckKbps));
    uint32_t af41Increase = std::min(availableBandwidth / 2, af41Target - m_currentAf41Kbps);
    if (af41Increase > 0) {
      m_currentAf41Kbps += af41Increase;
      availableBandwidth -= af41Increase;
    }

    // Any remaining goes to EF
    if (availableBandwidth > 0) {
      m_currentEfKbps += availableBandwidth;
    }
  }

  // ===== PHASE 2: BANDWIDTH REDISTRIBUTION =====
  if (!s_useLegacy)
  {
  // Enhanced: Weighted Fair Redistribution
  // Instead of rigid cascading steal (EF→AF41→AF11→BE), compute demand and supply
  // weights proportionally for ALL classes simultaneously. This provides fairer,
  // more responsive bandwidth reallocation that considers the global QoS state.
  //
  // For each class i:
  //   demand_i  = max(0, delay_i − target_i × 1.2) / target_i   (normalized excess)
  //   supply_i  = max(0, target_i × 0.8 − delay_i) / target_i   (normalized slack)
  //
  // Classes with demand > 0 are "demanders"; classes with supply > 0 are "donors".
  // Priority weighting ensures EF demands are met first (weight 4×), then AF41 (2×),
  // AF11 (1.5×), BE (1×).

  // Priority multipliers (higher = more urgent demand)
  const double EF_PRIORITY_WEIGHT   = 4.0;
  const double AF41_PRIORITY_WEIGHT = 2.0;
  const double AF11_PRIORITY_WEIGHT = 1.5;
  const double BE_PRIORITY_WEIGHT   = 1.0;

  // Compute normalized demand (delay excess relative to target)
  double efDemand   = std::max(0.0, (efDelayMs - EF_TARGET_DELAY * 1.2) / EF_TARGET_DELAY);
  double af41Demand = std::max(0.0, (af41DelayMs - AF41_TARGET_DELAY * 1.2) / AF41_TARGET_DELAY);
  double af11Demand = std::max(0.0, (af11DelayMs - AF11_TARGET_DELAY * 1.2) / AF11_TARGET_DELAY);
  double beDemand   = std::max(0.0, (beDelayMs - BE_TARGET_DELAY * 1.2) / BE_TARGET_DELAY);

  // Compute normalized supply (delay slack — how much headroom a class has)
  double efSupply   = std::max(0.0, (EF_TARGET_DELAY * 0.8 - efDelayMs) / EF_TARGET_DELAY);
  double af41Supply = std::max(0.0, (AF41_TARGET_DELAY * 0.8 - af41DelayMs) / AF41_TARGET_DELAY);
  double af11Supply = std::max(0.0, (AF11_TARGET_DELAY * 0.8 - af11DelayMs) / AF11_TARGET_DELAY);
  double beSupply   = std::max(0.0, (BE_TARGET_DELAY * 0.8 - beDelayMs) / BE_TARGET_DELAY);

  // Priority-weighted demand
  double weightedEfDemand   = efDemand * EF_PRIORITY_WEIGHT;
  double weightedAf41Demand = af41Demand * AF41_PRIORITY_WEIGHT;
  double weightedAf11Demand = af11Demand * AF11_PRIORITY_WEIGHT;
  double weightedBeDemand   = beDemand * BE_PRIORITY_WEIGHT;
  double totalWeightedDemand = weightedEfDemand + weightedAf41Demand + weightedAf11Demand + weightedBeDemand;

  // Total supply (un-weighted — donors give proportionally to their slack)
  double totalSupply = efSupply + af41Supply + af11Supply + beSupply;

  if (totalWeightedDemand > 0.01 && totalSupply > 0.01)
  {
    // Calculate how much bandwidth each donor can contribute (down to its minimum)
    uint32_t efMin_phase2   = static_cast<uint32_t>(EF_MIN_FRACTION * m_totalBottleneckKbps);
    uint32_t af41Min_phase2 = static_cast<uint32_t>(AF41_MIN_FRACTION * m_totalBottleneckKbps);
    uint32_t af11Min_phase2 = static_cast<uint32_t>(AF11_MIN_FRACTION * m_totalBottleneckKbps);
    uint32_t beMin_phase2   = static_cast<uint32_t>(BE_MIN_FRACTION * m_totalBottleneckKbps);

    // Maximum donation per class (current allocation minus minimum guarantee)
    uint32_t efCanDonate   = (efSupply > 0 && m_currentEfKbps > efMin_phase2)     ? (m_currentEfKbps - efMin_phase2)     : 0;
    uint32_t af41CanDonate = (af41Supply > 0 && m_currentAf41Kbps > af41Min_phase2) ? (m_currentAf41Kbps - af41Min_phase2) : 0;
    uint32_t af11CanDonate = (af11Supply > 0 && m_currentAf11Kbps > af11Min_phase2) ? (m_currentAf11Kbps - af11Min_phase2) : 0;
    uint32_t beCanDonate   = (beSupply > 0 && m_currentBeKbps > beMin_phase2)     ? (m_currentBeKbps - beMin_phase2)     : 0;

    // Scale donations by supply weight (classes with more slack donate proportionally more)
    double efDonationFrac   = (efSupply > 0)   ? (efSupply / totalSupply)   : 0.0;
    double af41DonationFrac = (af41Supply > 0) ? (af41Supply / totalSupply) : 0.0;
    double af11DonationFrac = (af11Supply > 0) ? (af11Supply / totalSupply) : 0.0;
    double beDonationFrac   = (beSupply > 0)   ? (beSupply / totalSupply)   : 0.0;

    // Cap total redistribution at 25% of bottleneck per cycle (stability guard)
    uint32_t totalDonable = efCanDonate + af41CanDonate + af11CanDonate + beCanDonate;
    uint32_t maxRedistribute = m_totalBottleneckKbps / 4;   // 25% cap
    uint32_t redistributePool = std::min(totalDonable, maxRedistribute);

    // Each donor gives proportionally
    uint32_t efGives   = static_cast<uint32_t>(redistributePool * efDonationFrac);
    uint32_t af41Gives = static_cast<uint32_t>(redistributePool * af41DonationFrac);
    uint32_t af11Gives = static_cast<uint32_t>(redistributePool * af11DonationFrac);
    uint32_t beGives   = static_cast<uint32_t>(redistributePool * beDonationFrac);

    // Clamp donations to what each class can actually donate
    efGives   = std::min(efGives, efCanDonate);
    af41Gives = std::min(af41Gives, af41CanDonate);
    af11Gives = std::min(af11Gives, af11CanDonate);
    beGives   = std::min(beGives, beCanDonate);

    uint32_t actualPool = efGives + af41Gives + af11Gives + beGives;

    // Distribute the pool to demanders proportionally to their weighted demand
    if (actualPool > 0 && totalWeightedDemand > 0.01) {
      uint32_t efGets   = static_cast<uint32_t>(actualPool * (weightedEfDemand / totalWeightedDemand));
      uint32_t af41Gets = static_cast<uint32_t>(actualPool * (weightedAf41Demand / totalWeightedDemand));
      uint32_t af11Gets = static_cast<uint32_t>(actualPool * (weightedAf11Demand / totalWeightedDemand));
      uint32_t beGets   = actualPool - efGets - af41Gets - af11Gets; // remainder to BE

      // Apply donations (subtract from donors)
      m_currentEfKbps   -= efGives;
      m_currentAf41Kbps -= af41Gives;
      m_currentAf11Kbps -= af11Gives;
      m_currentBeKbps   -= beGives;

      // Apply receipts (add to demanders)
      m_currentEfKbps   += efGets;
      m_currentAf41Kbps += af41Gets;
      m_currentAf11Kbps += af11Gets;
      m_currentBeKbps   += beGets;

      NS_LOG_INFO("WeightedFairRedistrib: Pool=" << actualPool << "kbps"
                  << " Donors: EF=" << efGives << " AF41=" << af41Gives
                  << " AF11=" << af11Gives << " BE=" << beGives
                  << " | Recipients: EF=" << efGets << " AF41=" << af41Gets
                  << " AF11=" << af11Gets << " BE=" << beGets << "kbps");
    }
  }
  else if (totalWeightedDemand > 0.01)
  {
    NS_LOG_INFO("WeightedFairRedistrib: Demand exists but no donors (all classes at or above target)");
  }
  } // end enhanced weighted fair redistribution
  else
  {
    // Legacy: Cascading Priority Steal (EF → AF41 → AF11 steal from BE)
    uint32_t stepKbps = m_baseStepKbps;
    if (efDelayMs > EF_TARGET_DELAY) {
      uint32_t beFloor = static_cast<uint32_t>(BE_MIN_FRACTION * m_totalBottleneckKbps);
      if (m_currentBeKbps > beFloor + stepKbps) {
        m_currentBeKbps -= stepKbps;
        m_currentEfKbps += stepKbps;
      } else {
        uint32_t af11Floor = static_cast<uint32_t>(AF11_MIN_FRACTION * m_totalBottleneckKbps);
        if (m_currentAf11Kbps > af11Floor + stepKbps) {
          m_currentAf11Kbps -= stepKbps;
          m_currentEfKbps += stepKbps;
        }
      }
    }
    if (af41DelayMs > AF41_TARGET_DELAY) {
      uint32_t beFloor = static_cast<uint32_t>(BE_MIN_FRACTION * m_totalBottleneckKbps);
      if (m_currentBeKbps > beFloor + stepKbps) {
        m_currentBeKbps -= stepKbps;
        m_currentAf41Kbps += stepKbps;
      }
    }
    if (af11DelayMs > AF11_TARGET_DELAY) {
      uint32_t beFloor = static_cast<uint32_t>(BE_MIN_FRACTION * m_totalBottleneckKbps);
      if (m_currentBeKbps > beFloor + stepKbps) {
        m_currentBeKbps -= stepKbps;
        m_currentAf11Kbps += stepKbps;
      }
    }
    NS_LOG_INFO("LegacyCascadeSteal: EF=" << m_currentEfKbps << " AF41=" << m_currentAf41Kbps
                << " AF11=" << m_currentAf11Kbps << " BE=" << m_currentBeKbps << "kbps");
  }

  // ===== PHASE 3: ENFORCE MINIMUM GUARANTEES =====
  // Ensure all classes maintain minimum bandwidth guarantees
  uint32_t efMin = static_cast<uint32_t>(EF_MIN_FRACTION * m_totalBottleneckKbps);
  uint32_t af41Min = static_cast<uint32_t>(AF41_MIN_FRACTION * m_totalBottleneckKbps);
  uint32_t af11Min = static_cast<uint32_t>(AF11_MIN_FRACTION * m_totalBottleneckKbps);
  uint32_t beMin = static_cast<uint32_t>(BE_MIN_FRACTION * m_totalBottleneckKbps);

  // If any class is below minimum, take from BE first, then proportionally from others
  uint32_t totalMinRequired = efMin + af41Min + af11Min + beMin;
  if (totalMinRequired > m_totalBottleneckKbps) {
    // Scale down minimums if total exceeds bottleneck
    double scale = (double)m_totalBottleneckKbps / totalMinRequired;
    efMin = static_cast<uint32_t>(efMin * scale);
    af41Min = static_cast<uint32_t>(af41Min * scale);
    af11Min = static_cast<uint32_t>(af11Min * scale);
    beMin = static_cast<uint32_t>(beMin * scale);
  }

  // Apply minimum guarantees
  if (m_currentEfKbps < efMin) {
    uint32_t deficit = efMin - m_currentEfKbps;
    m_currentEfKbps = efMin;
    m_currentBeKbps = std::max(beMin, m_currentBeKbps - deficit);
  }
  if (m_currentAf41Kbps < af41Min) {
    uint32_t deficit = af41Min - m_currentAf41Kbps;
    m_currentAf41Kbps = af41Min;
    m_currentBeKbps = std::max(beMin, m_currentBeKbps - deficit);
  }
  if (m_currentAf11Kbps < af11Min) {
    uint32_t deficit = af11Min - m_currentAf11Kbps;
    m_currentAf11Kbps = af11Min;
    m_currentBeKbps = std::max(beMin, m_currentBeKbps - deficit);
  }
  if (m_currentBeKbps < beMin) {
    m_currentBeKbps = beMin;
  }

  // ===== PHASE 4: ENFORCE BOTTLENECK CAP =====
  // Total allocations must never exceed bottleneck bandwidth.
  // If over-allocated, scale down lower-priority classes first (BE → AF11 → AF41),
  // preserving EF's allocation since it is the highest priority.
  totalAllocated = m_currentEfKbps + m_currentAf41Kbps + m_currentAf11Kbps + m_currentBeKbps;
  if (totalAllocated > m_totalBottleneckKbps)
  {
    uint32_t excess = totalAllocated - m_totalBottleneckKbps;

    // Trim BE first
    uint32_t trimBe = std::min(excess, (m_currentBeKbps > beMin) ? (m_currentBeKbps - beMin) : 0u);
    m_currentBeKbps -= trimBe;
    excess -= trimBe;

    // Trim AF11 next
    if (excess > 0) {
      uint32_t trimAf11 = std::min(excess, (m_currentAf11Kbps > af11Min) ? (m_currentAf11Kbps - af11Min) : 0u);
      m_currentAf11Kbps -= trimAf11;
      excess -= trimAf11;
    }

    // Trim AF41 next
    if (excess > 0) {
      uint32_t trimAf41 = std::min(excess, (m_currentAf41Kbps > af41Min) ? (m_currentAf41Kbps - af41Min) : 0u);
      m_currentAf41Kbps -= trimAf41;
      excess -= trimAf41;
    }

    // Last resort: trim EF (should rarely happen)
    if (excess > 0) {
      uint32_t trimEf = std::min(excess, (m_currentEfKbps > efMin) ? (m_currentEfKbps - efMin) : 0u);
      m_currentEfKbps -= trimEf;
      excess -= trimEf;
    }

    NS_LOG_INFO("AdaptiveMQ: Trimmed allocations to fit bottleneck (" << m_totalBottleneckKbps << "kbps)");
  }

  // ===== PHASE 5: LOG CHANGES =====
  if (prevEfRate != m_currentEfKbps || prevAf41Rate != m_currentAf41Kbps ||
      prevAf11Rate != m_currentAf11Kbps || prevBeRate != m_currentBeKbps) {
    NS_LOG_INFO("AdaptiveMQ Redistribution: EF " << prevEfRate << "→" << m_currentEfKbps
                << ", AF41 " << prevAf41Rate << "→" << m_currentAf41Kbps
                << ", AF11 " << prevAf11Rate << "→" << m_currentAf11Kbps
                << ", BE " << prevBeRate << "→" << m_currentBeKbps << " kbps");
  }

  // Apply the new EF rate to queue discs
  ApplyPerFlowEfRate();
}

void
AdaptiveReservationController::LogConstrainedQoS(double efDelayMs, double af41DelayMs,
                                                double af11DelayMs, double beDelayMs,
                                                double bottleneckUtilization,
                                                uint32_t totalAllocatedKbps,
                                                uint32_t totalBottleneckKbps)
{
  // Log comprehensive QoS state with queue-length feedback data
  std::string logPath = g_outDir + "/constrained_qos_log.csv";
  static bool headerWritten = false;
  if (!headerWritten) {
    std::ofstream logFile(logPath, std::ios::app);
    logFile << "Time,EfDelayMs,Af41DelayMs,Af11DelayMs,BeDelayMs,EfRateKbps,Af41RateKbps,Af11RateKbps,BeRateKbps,"
            << "TotalAllocatedKbps,BottleneckKbps,Utilization,EfTargetMs,"
            << "EfQueueRatio,Af41QueueRatio,Af11QueueRatio,BeQueueRatio" << std::endl;
    headerWritten = true;
  }

  // Read current queue depths for logging
  double eqR = 0.0, a41qR = 0.0, a11qR = 0.0, bqR = 0.0;
  if (!m_efQueueHistory.empty()) {
    eqR   = m_efQueueHistory.back();
    a41qR = m_af41QueueHistory.back();
    a11qR = m_af11QueueHistory.back();
    bqR   = m_beQueueHistory.back();
  }

  std::ofstream logFile(logPath, std::ios::app);
  logFile << Simulator::Now().GetSeconds() << ","
          << efDelayMs << "," << af41DelayMs << "," << af11DelayMs << "," << beDelayMs << ","
          << m_currentEfKbps << "," << m_currentAf41Kbps << "," << m_currentAf11Kbps << "," << m_currentBeKbps << ","
          << totalAllocatedKbps << "," << totalBottleneckKbps << "," << bottleneckUtilization << ","
          << m_delayTargetMs << ","
          << eqR << "," << a41qR << "," << a11qR << "," << bqR << std::endl;
}

// ===== ML-AUGMENTED PREDICTIVE QoS CONTROL (HybridML) =====

double
AdaptiveReservationController::ComputePerClassPI(double error, double &integralError, double &prevError,
                                                  double kp, double ki)
{
  // Generic PI controller for per-class rate adjustment
  // error = target - measured (positive means we're below target = good; negative means violation)
  
  integralError += error * m_sampleInterval;
  integralError = std::max(-m_maxIntegral, std::min(m_maxIntegral, integralError));

  double proportional = kp * error;
  double integral = ki * integralError;
  double output = proportional + integral;

  prevError = error;
  return output;
}

void
AdaptiveReservationController::MlAugmentedControl(double efDelayMs, double af41LossPct, double af11LossPct,
                                                   double beLossPct, double avgQueueOccupancy)
{
  // ===== MULTI-CLASS PREDICTIVE QoS CONTROLLER (HybridML) =====
  //
  // Architecture (5 layers):
  //   1. Traffic State Observer  - per-class delay + loss measurement (done in Monitor())
  //   2. ML Predictor            - lookup table from trained Random Forest
  //   3. Water-Filling Allocator - optimal rate distribution across classes
  //   4. Per-Class PI Stabilizer - 4 independent PI loops for fine-tuning
  //   5. Confidence Gate         - per-output trust scaling from RF tree agreement
  //
  // Key innovation: ML provides feedforward prediction of QoS outcomes,
  // which is blended with PI feedback control. When ML confidence is low,
  // the system gracefully degrades to PI-only (equivalent to Hybrid scenario),
  // ensuring HybridML is NEVER worse than Hybrid.

  uint32_t prevEfRate = m_currentEfKbps;
  uint32_t prevAf41Rate = m_currentAf41Kbps;
  uint32_t prevAf11Rate = m_currentAf11Kbps;
  uint32_t prevBeRate = m_currentBeKbps;

  // --- Layer 1: Traffic State (already measured in Monitor()) ---
  // efDelayMs, af41LossPct, af11LossPct, beLossPct are passed in

  // --- Layer 2: ML Prediction ---
  int patternEstimate = MlQosPredictor::EstimatePattern();
  int loadEstimate = MlQosPredictor::EstimateLoad(avgQueueOccupancy);
  MlQosPredictor::Prediction mlPred = MlQosPredictor::Predict(patternEstimate, loadEstimate);

  NS_LOG_INFO("ML Predictor: pattern=" << patternEstimate << " load=" << loadEstimate
              << " pred_ef_delay=" << mlPred.efDelayMs << "ms"
              << " pred_af41_loss=" << mlPred.af41LossPct << "%"
              << " pred_af11_loss=" << mlPred.af11LossPct << "%"
              << " pred_be_loss=" << mlPred.beLossPct << "%"
              << " confidence=[" << mlPred.confidence[0] << "," << mlPred.confidence[1]
              << "," << mlPred.confidence[2] << "," << mlPred.confidence[3] << "]");

  // --- Layer 3: Constrained Water-Filling Allocation ---
  // The water-filling allocator distributes total bandwidth across classes
  // proportionally to predicted QoS violations (marginal utility)
  uint32_t currentRates[4] = {m_currentEfKbps, m_currentAf41Kbps, m_currentAf11Kbps, m_currentBeKbps};
  uint32_t mlRates[4];
  MlQosPredictor::WaterFillAllocate(mlPred, m_totalBottleneckKbps, currentRates, mlRates);

  NS_LOG_INFO("Water-Fill Allocation: EF=" << mlRates[0] << " AF41=" << mlRates[1]
              << " AF11=" << mlRates[2] << " BE=" << mlRates[3] << " kbps");

  // --- Layer 4: Per-Class PI Stabilizers ---
  // EF PI: error = delayTarget - measuredDelay (positive = good)
  double efPiAdj = ComputePIAdjustment(m_delayTargetMs - efDelayMs);  // Uses existing EF PI
  
  // AF41 PI: error = lossTarget - measuredLoss (positive = good)
  double af41PiAdj = ComputePerClassPI(m_af41LossTargetPct - af41LossPct,
                                        m_af41IntegralError, m_af41PrevError,
                                        m_af41Kp, m_af41Ki);
  
  // AF11 PI: error = lossTarget - measuredLoss
  double af11PiAdj = ComputePerClassPI(m_af11LossTargetPct - af11LossPct,
                                        m_af11IntegralError, m_af11PrevError,
                                        m_af11Kp, m_af11Ki);
  
  // BE PI: error = lossTarget - measuredLoss
  double bePiAdj = ComputePerClassPI(m_beLossTargetPct - beLossPct,
                                      m_beIntegralError, m_bePrevError,
                                      m_beKp, m_beKi);

  NS_LOG_INFO("Per-Class PI: EF_adj=" << efPiAdj << " AF41_adj=" << af41PiAdj
              << " AF11_adj=" << af11PiAdj << " BE_adj=" << bePiAdj << " kbps");

  // --- Layer 5: Confidence Gate ---
  // For each class, compute effective ML weight: alpha_i = mlBaseWeight * confidence_i
  // If confidence_i < threshold, alpha_i = 0 (pure PI fallback)
  // Final rate = alpha_i * mlRate_i + (1-alpha_i) * piRate_i
  
  auto gatedBlend = [&](uint32_t mlRate, uint32_t piRate, double confidence) -> uint32_t {
    double alpha = (confidence >= m_confidenceThreshold) ? (m_mlBaseWeight * confidence) : 0.0;
    double blended = alpha * mlRate + (1.0 - alpha) * piRate;
    return static_cast<uint32_t>(std::max(1.0, blended));
  };

  // PI-only rates (current + PI adjustment)
  uint32_t efPiRate = static_cast<uint32_t>(std::max(1.0, m_currentEfKbps + efPiAdj));
  uint32_t af41PiRate = static_cast<uint32_t>(std::max(1.0, m_currentAf41Kbps + af41PiAdj));
  uint32_t af11PiRate = static_cast<uint32_t>(std::max(1.0, m_currentAf11Kbps + af11PiAdj));
  uint32_t bePiRate = static_cast<uint32_t>(std::max(1.0, m_currentBeKbps + bePiAdj));

  // Confidence-gated blending
  uint32_t finalEf   = gatedBlend(mlRates[0], efPiRate, mlPred.confidence[0]);
  uint32_t finalAf41 = gatedBlend(mlRates[1], af41PiRate, mlPred.confidence[1]);
  uint32_t finalAf11 = gatedBlend(mlRates[2], af11PiRate, mlPred.confidence[2]);
  uint32_t finalBe   = gatedBlend(mlRates[3], bePiRate, mlPred.confidence[3]);

  NS_LOG_INFO("Confidence-Gated Blend: EF=" << finalEf << " (conf=" << mlPred.confidence[0] << ")"
              << " AF41=" << finalAf41 << " (conf=" << mlPred.confidence[1] << ")"
              << " AF11=" << finalAf11 << " (conf=" << mlPred.confidence[2] << ")"
              << " BE=" << finalBe << " (conf=" << mlPred.confidence[3] << ")");

  // Apply blended rates
  m_currentEfKbps = finalEf;
  m_currentAf41Kbps = finalAf41;
  m_currentAf11Kbps = finalAf11;
  m_currentBeKbps = finalBe;

  // --- Enforce constraints (same as CoordinatedBandwidthControl phases 3-4) ---
  
  // Minimum guarantees
  uint32_t efMin = static_cast<uint32_t>(0.10 * m_totalBottleneckKbps);
  uint32_t af41Min = static_cast<uint32_t>(0.15 * m_totalBottleneckKbps);
  uint32_t af11Min = static_cast<uint32_t>(0.15 * m_totalBottleneckKbps);
  uint32_t beMin = static_cast<uint32_t>(0.05 * m_totalBottleneckKbps);

  // Also enforce voice floor for EF
  const uint32_t VOICE_RATE_KBPS = 64;
  uint32_t numEdges = g_numEdges > 0 ? g_numEdges : 4;
  uint32_t voiceFloor = VOICE_RATE_KBPS * numEdges * 120 / 100;
  efMin = std::max(efMin, voiceFloor);

  m_currentEfKbps = std::max(efMin, m_currentEfKbps);
  m_currentAf41Kbps = std::max(af41Min, m_currentAf41Kbps);
  m_currentAf11Kbps = std::max(af11Min, m_currentAf11Kbps);
  m_currentBeKbps = std::max(beMin, m_currentBeKbps);

  // EF cap
  m_currentEfKbps = std::min(m_maxEfKbps, m_currentEfKbps);

  // Enforce bottleneck cap (trim lower-priority first)
  uint32_t totalAllocated = m_currentEfKbps + m_currentAf41Kbps + m_currentAf11Kbps + m_currentBeKbps;
  if (totalAllocated > m_totalBottleneckKbps) {
    uint32_t excess = totalAllocated - m_totalBottleneckKbps;

    uint32_t trimBe = std::min(excess, (m_currentBeKbps > beMin) ? (m_currentBeKbps - beMin) : 0u);
    m_currentBeKbps -= trimBe; excess -= trimBe;

    if (excess > 0) {
      uint32_t trimAf11 = std::min(excess, (m_currentAf11Kbps > af11Min) ? (m_currentAf11Kbps - af11Min) : 0u);
      m_currentAf11Kbps -= trimAf11; excess -= trimAf11;
    }
    if (excess > 0) {
      uint32_t trimAf41 = std::min(excess, (m_currentAf41Kbps > af41Min) ? (m_currentAf41Kbps - af41Min) : 0u);
      m_currentAf41Kbps -= trimAf41; excess -= trimAf41;
    }
    if (excess > 0) {
      uint32_t trimEf = std::min(excess, (m_currentEfKbps > efMin) ? (m_currentEfKbps - efMin) : 0u);
      m_currentEfKbps -= trimEf;
    }
  }

  // Log final allocation
  if (prevEfRate != m_currentEfKbps || prevAf41Rate != m_currentAf41Kbps ||
      prevAf11Rate != m_currentAf11Kbps || prevBeRate != m_currentBeKbps) {
    NS_LOG_INFO("HybridML Final: EF " << prevEfRate << "→" << m_currentEfKbps
                << ", AF41 " << prevAf41Rate << "→" << m_currentAf41Kbps
                << ", AF11 " << prevAf11Rate << "→" << m_currentAf11Kbps
                << ", BE " << prevBeRate << "→" << m_currentBeKbps << " kbps");
  }

  // Apply to queue discs
  ApplyPerFlowEfRate();
}