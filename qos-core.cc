#include <ns3/log.h>
#include <ns3/traffic-control-module.h>
#include <ns3/network-module.h>
#include <ns3/internet-module.h>
#include <ns3/udp-socket-factory.h>
#include <algorithm>
#include <cmath>
#include <deque>
#include <iostream>
#include <algorithm>

NS_LOG_COMPONENT_DEFINE("QosCore");

#include "classful-tbf-queue-disc.h"
#include "rsvp-like-controller.h"
// #include "adaptive-reservation-controller.h"  // Temporarily disabled
#include "udp-cbr-app.h"
#include "utils.h"
#include "simulation-config.h"


// NS_LOG_COMPONENT_DEFINE("RSVPLikeController");  // Removed duplicate - defined in rsvp-like-controller.cc

// === RSVPLikeController Implementation ===

// RSVPLikeController implementation moved to rsvp-like-controller.cc

// AdaptiveReservationController: real implementation is in adaptive-reservation-controller.cc.
// The stub class that was here has been removed to avoid shadowing.

// Resource monitoring structures
