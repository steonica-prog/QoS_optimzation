#ifndef ADAPTIVE_RESERVATION_CONTROLLER_H
#define ADAPTIVE_RESERVATION_CONTROLLER_H

#include "ns3/core-module.h"
#include "ns3/network-module.h"
#include "ns3/internet-module.h"
#include "ns3/flow-monitor-module.h"
#include "ns3/applications-module.h"
#include "ns3/traffic-control-module.h"
#include "ml-qos-predictor.h"

// Adaptive Reservation Controller for dynamic EF rate adjustment
// Supports two modes:
//   Hybrid:   PI controller + statistical prediction (existing)
//   HybridML: ML-augmented multi-class predictive QoS control (novel)
class AdaptiveReservationController
{
public:
  static void Init(ns3::Ptr<ns3::FlowMonitor> monitor, ns3::Ptr<ns3::Ipv4FlowClassifier> classifier,
                   ns3::ApplicationContainer voiceApps, ns3::ApplicationContainer bgApps,
                   uint32_t initialEfKbps, uint32_t stepKbps = 20, double sampleInterval = 0.1,
                   uint32_t maxEfKbps = 800, double delayTargetMs = 30.0, uint32_t totalBottleneckKbps = 2000,
                   bool enableMlPredictor = false);

private:
  static void Monitor();
  static void ApplyPerFlowEfRate();

  // Enhanced adaptive control helper methods
  static double ComputeStabilityCost();
  static double ComputeAdaptiveStepMultiplier(double totalCost);
  static double PredictOptimalRate(double currentDelay, double currentUtilization);
  static uint32_t PredictOptimalRate(double currentDelay, uint32_t currentRate);
  static int32_t ApplyRateSmoothing(int32_t rawAdjustment);
  static uint32_t ApplyRateSmoothing(uint32_t newRate);
  static double CalculateUtilization();
  static double ComputePIAdjustment(double error);
  static double ComputeAdaptiveStep(double error);
  static double ComputeObjectiveCost(double delay, double utilization, double stability);

  // Core components
  static ns3::Ptr<ns3::FlowMonitor> m_monitor;
  static ns3::Ptr<ns3::Ipv4FlowClassifier> m_classifier;
  static ns3::ApplicationContainer m_voiceApps;
  static ns3::ApplicationContainer m_bgApps;

  // Rate control parameters
  static uint32_t m_currentEfKbps;
  static uint32_t m_baseStepKbps;
  static double m_sampleInterval;
  static uint32_t m_maxEfKbps;
  static double m_delayTargetMs;

  // PI Controller parameters
  static double m_kp;              // Proportional gain
  static double m_ki;              // Integral gain
  static double m_integralError;   // Accumulated integral error
  static double m_prevError;       // Previous error for derivative
  static double m_maxIntegral;     // Anti-windup limit

  // Multi-objective optimization
  static double m_utilizationTarget;    // Target bandwidth utilization (0.0-1.0)
  static double m_stabilityWeight;      // Weight for stability in objective function

  // Adaptive step sizing
  static double m_minStepMultiplier;
  static double m_maxStepMultiplier;

  // Performance tracking
  static double m_prevDelayMs;
  static double m_prevUtilization;
  static uint32_t m_consecutiveOverTarget;
  static uint32_t m_consecutiveUnderTarget;

  // Trend analysis
  static std::deque<double> m_delayHistory;
  static std::deque<double> m_rateHistory;
  static size_t m_historySize;

  // Windowed delay measurement: track previous FlowMonitor cumulative stats
  // so Monitor() computes delay over the most recent interval, not lifetime average.
  struct PrevFlowStats {
    uint64_t rxPackets = 0;
    double delaySumSec = 0.0;
  };
  static std::map<ns3::FlowId, PrevFlowStats> m_prevFlowStats;

  // === RESOURCE-AWARE ENHANCEMENTS ===

  // Resource monitoring structures
  struct ResourceState {
    double networkUtilization;    // Current link utilization (0-1)
    double queueOccupancy;        // Queue fill ratio (0-1)
    double bufferUtilization;     // Buffer usage (0-1)
    uint32_t activeFlowsEF;       // Active EF flows
    uint32_t activeFlowsAF;       // Active AF flows
    uint32_t activeFlowsBE;       // Active BE flows
    double availableBandwidth;    // Available bandwidth (Mbps)
    double cpuUtilization;        // Edge/fog CPU usage (0-1)
    double memoryUtilization;     // Memory usage (0-1)
    double timestamp;             // When this state was recorded
  };

  // SLA requirements per class
  struct SLATargets {
    double efMaxDelayMs;          // Max acceptable delay for EF
    double efMaxJitterMs;         // Max acceptable jitter for EF
    double efMinThroughputPct;    // Min throughput guarantee for EF
    double afMaxDelayMs;          // Max acceptable delay for AF
    double afMaxLossPct;          // Max acceptable loss for AF
    double beMinFairSharePct;     // Min fair share for BE
  };

  // Resource allocation decisions
  struct ResourceAllocation {
    uint32_t efKbps;              // Allocated EF bandwidth
    uint32_t afKbps;              // Allocated AF bandwidth
    uint32_t beKbps;              // Allocated BE bandwidth
    double efPriorityWeight;      // EF scheduling weight
    double afPriorityWeight;      // AF scheduling weight
    double bePriorityWeight;      // BE scheduling weight
    double timestamp;             // When allocation was made
  };

  // Resource-aware methods
  static void Init(ns3::Ptr<ns3::FlowMonitor> monitor, ns3::Ptr<ns3::Ipv4FlowClassifier> classifier,
                   ns3::ApplicationContainer voiceApps, ns3::ApplicationContainer bgApps,
                   double networkWeight = 0.4, double computeWeight = 0.3, double slaWeight = 0.3);

  static void MonitorResources();
  static void UpdateResourceState();
  static void CheckResourceConstraints();
  static void AdaptResourceAllocations();
  static ResourceAllocation ComputeOptimalAllocation();
  static double ComputeResourcePressure();
  static double ComputeSLAPressure();
  static void ApplyResourceAllocation(const ResourceAllocation& alloc);

  // Resource estimation helpers
  static double EstimateQueueOccupancy();
  static double EstimateCpuUtilization();
  static double EstimateMemoryUtilization();

  // Queue and scheduling updates
  static void UpdateQueueDisciplineAllocations(const ResourceAllocation& alloc);
  static void UpdateSchedulingWeights(const ResourceAllocation& alloc);
  static void LogResourceAllocation(const ResourceAllocation& alloc);

  // Resource-aware static members
  static ResourceState m_currentResources;
  static SLATargets m_slaTargets;
  static std::deque<ResourceState> m_resourceHistory;
  static std::deque<ResourceAllocation> m_allocationHistory;
  static size_t m_resourceHistorySize;

  // Resource monitoring parameters
  static double m_resourceMonitoringInterval;
  static double m_resourceAdaptationThreshold;

  // Cross-layer optimization weights
  static double m_networkWeight;
  static double m_computeWeight;
  static double m_slaWeight;

  // === CONSTRAINED QOS CONTROL ENHANCEMENTS ===

  // Bottleneck-aware parameters
  static uint32_t m_totalBottleneckKbps;
  static double m_efMinFraction;
  static double m_efMaxFraction;

  // Multi-class bandwidth allocations
  static uint32_t m_currentAf41Kbps;
  static uint32_t m_currentAf11Kbps;
  static uint32_t m_currentBeKbps;

  // Constrained QoS control methods
  static double CalculateBottleneckUtilization();
  static void CoordinatedBandwidthControl(double efDelayMs, double af41DelayMs,
                                         double af11DelayMs, double beDelayMs,
                                         double bottleneckUtilization);
  static void LogConstrainedQoS(double efDelayMs, double af41DelayMs,
                               double af11DelayMs, double beDelayMs,
                               double bottleneckUtilization,
                               uint32_t totalAllocatedKbps,
                               uint32_t totalBottleneckKbps);

  // === QUEUE-LENGTH FEEDBACK & WEIGHTED REDISTRIBUTION ===

  // Aggregate queue depths across all ClassfulTbfQueueDisc instances per band
  // Returns average queue occupancy ratio (0.0–1.0) for each traffic class
  static void AggregateQueueDepths(double &efQueueRatio, double &af41QueueRatio,
                                   double &af11QueueRatio, double &beQueueRatio);

  // Queue-length feedback parameters
  static double m_queueFeedbackGain;     // β: how strongly queue depth augments delay (default 0.3)
  static double m_queueTargetRatio;      // Target queue fill ratio (default 0.3 = 30%)

  // Queue depth history (per-class running average)
  static std::deque<double> m_efQueueHistory;
  static std::deque<double> m_af41QueueHistory;
  static std::deque<double> m_af11QueueHistory;
  static std::deque<double> m_beQueueHistory;

  // === ML-AUGMENTED PREDICTIVE QoS CONTROL (HybridML) ===
  
  // ML predictor toggle
  static bool m_useMlPredictor;           // true = HybridML mode, false = Hybrid (PI-only)
  
  // Per-class PI controllers for multi-class control (HybridML adds AF41, AF11, BE PI loops)
  static double m_af41IntegralError;       // AF41 PI integral accumulator
  static double m_af11IntegralError;       // AF11 PI integral accumulator
  static double m_beIntegralError;         // BE PI integral accumulator
  static double m_af41PrevError;           // AF41 previous error
  static double m_af11PrevError;           // AF11 previous error
  static double m_bePrevError;             // BE previous error

  // Per-class PI gains (configurable, defaults match EF controller)
  static double m_af41Kp, m_af41Ki;
  static double m_af11Kp, m_af11Ki;
  static double m_beKp, m_beKi;

  // Confidence gate threshold
  static double m_confidenceThreshold;     // Below this, ML contribution is suppressed (default 0.5)
  
  // ML prediction blending weight (alpha): final_rate = alpha*ML + (1-alpha)*PI
  // alpha is dynamically scaled by per-output confidence
  static double m_mlBaseWeight;            // Base ML weight when confidence = 1.0 (default 0.6)

  // Per-class SLA targets for multi-class PI control
  static double m_af41LossTargetPct;       // AF41 target max loss % (default 3.0)
  static double m_af11LossTargetPct;       // AF11 target max loss % (default 5.0)
  static double m_beLossTargetPct;         // BE target max loss % (default 10.0)
  
  // Loss measurement tracking (for per-class PI feedback in HybridML)
  struct PrevLossStats {
    uint64_t txPackets = 0;
    uint64_t lostPackets = 0;
  };
  static std::map<uint16_t, PrevLossStats> m_prevLossStats;  // Keyed by port

  // ML-specific helper methods
  static double ComputePerClassPI(double error, double &integralError, double &prevError,
                                  double kp, double ki);
  static void MlAugmentedControl(double efDelayMs, double af41LossPct, double af11LossPct,
                                 double beLossPct, double avgQueueOccupancy);
};

#endif // ADAPTIVE_RESERVATION_CONTROLLER_H