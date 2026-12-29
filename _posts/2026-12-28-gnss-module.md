---
layout: gtsam-post
title: "Introducing the GNSS module in GTSAM"
description: "Learn how GTSAM combines raw satellite observations, inertial measurements, and odometry in a tightly coupled navigation system."
---

{:newtab: target="_blank" rel="noopener noreferrer"}

By [Frank Dellaert](https://dellaert.github.io/){:newtab}, [Kosuke Inoue](https://github.com/inuex35){:newtab}, [Sammy Guo](https://github.com/masoug){:newtab}, [@DLuminary](https://github.com/DLuminary){:newtab}, and [@scottiyio](https://github.com/scottiyio){:newtab}

A robot driving between tall buildings can lose its [GPS](https://gssc.esa.int/navipedia/index.php/GPS){:newtab} position fix even while its receiver tracks several satellites.
Buildings block some signals, and reflections from nearby walls can introduce [multipath](https://gssc.esa.int/navipedia/index.php/Multipath){:newtab} errors.
That can leave the receiver with too few reliable measurements to compute a position on its own.

With GTSAM’s new [`gnss` module](https://github.com/borglab/gtsam/tree/develop/gtsam/gnss){:newtab}, users can combine the remaining [satellite observations](https://gssc.esa.int/navipedia/index.php/GNSS_Basic_Observables){:newtab} with wheel odometry and inertial measurements in a single factor graph.
In this **tightly coupled** approach, each satellite observation constrains the robot’s trajectory directly.
For example, wheel encoders and an inertial measurement unit (IMU) help predict how the robot moves.
If we have an estimate of the receiver’s clock bias, even a single range measurement can refine that prediction along the line of sight to the satellite.

In a factor graph, each measurement factor connects the variables we use to predict the measurement.
For example, [`GPSFactor`](https://borglab.github.io/gtsam/gpsfactorexample/){:newtab} compares a position fix with the position component of the robot’s pose.
For raw observations from [global navigation satellite systems (GNSS)](https://gssc.esa.int/navipedia/index.php/GNSS){:newtab} such as GPS and [Galileo](https://gssc.esa.int/navipedia/index.php/Galileo){:newtab}, the prediction also depends on the satellite’s position and on the clocks of the satellite and the receiver.

[**Explore the interactive factor-graph roadmap ↗**](https://borglab.github.io/gtsam/gnss-walkthrough/index.html){:newtab}

On the roadmap, solid outlines mark runnable examples and dashed outlines mark [GTSAM user guides](https://borglab.github.io/gtsam/gnss/){:newtab}.
ESA’s [Navipedia](https://gssc.esa.int/navipedia/){:newtab} covers the underlying satellite navigation concepts.

## Standalone positioning

A GNSS receiver estimates the distance to each satellite from the travel time of its signal.
Multiplying the measured travel time by the speed of light gives an apparent distance called a [*pseudorange*](https://gssc.esa.int/navipedia/index.php/GNSS_Basic_Observables#Pseudorange){:newtab}.
If the receiver’s clock runs ahead of GPS time, the measured travel times are too long, so every satellite appears farther away. In addition to clock discrepancies, other reasons for errors include atmosphere, hardware delays, multipath etc.



Observations from different directions help distinguish true motion from a [receiver clock error](https://gssc.esa.int/navipedia/index.php/Clock_Modelling){:newtab}.
As the robot moves, it may approach one satellite and recede from another.
A clock error, on the other hand, shifts all pseudoranges by the same amount.
In [single-point positioning](https://gssc.esa.int/navipedia/index.php/Code_Based_Positioning_%28SPS%29){:newtab}, we use [`PseudorangeFactor`](https://borglab.github.io/gtsam/singlepointpositioningexample/){:newtab} to estimate the antenna position and receiver clock bias together. For multipath errors we can use GTSAM's built-in robust error modeling, which can reduce the effect of outlier satellites, sometimes reducing error by an order of magnitude.


[Carrier phase](https://gssc.esa.int/navipedia/index.php/GNSS_Basic_Observables#Carrier_phase){:newtab} provides a precise measure of changes in distance.
When the receiver first tracks a radio signal, it measures the fractional part of a cycle.
The unknown number of whole cycles is the [*integer ambiguity*](https://gssc.esa.int/navipedia/index.php/Carrier_Phase_Ambiguity_Fixing){:newtab}.
As long as the receiver maintains lock, the ambiguity stays constant and cancels when we subtract successive phase measurements.
We use this property to estimate motion in the [carrier-phase odometry notebook](https://borglab.github.io/gtsam/gnssodometryexample/){:newtab}.

<!-- The standalone and Doppler SVGs come from the FGZ panels in
     borglab/gtsam@15753b7ea, gtsam/gnss/doc/fgz/render.sh. -->
<figure>
  <a href="{{ '/assets/images/gnss-module/table-1-standalone-positioning.svg' | relative_url }}" target="_blank" rel="noopener noreferrer">
    <img src="{{ '/assets/images/gnss-module/table-1-standalone-positioning.svg' | relative_url }}" width="960" alt="The graphs show how carrier phase adds ambiguity variables and how precise point positioning adds atmospheric delays to the position and clock variables.">
  </a>
  <figcaption>Each black square represents a factor. Lines connect it to the variables on which its prediction depends. The right column includes carrier phase ambiguities (green), and the bottom row includes atmospheric delays.</figcaption>
</figure>

For [precise point positioning](https://gssc.esa.int/navipedia/index.php/Precise_Point_Positioning){:newtab}, we also model the effect of the atmosphere on the signals.
Assuming we have access to each satellite’s path through the ionosphere, we can estimate an [ionospheric delay](https://gssc.esa.int/navipedia/index.php/Ionospheric_Delay){:newtab} for each line of sight.
For the wet component of the [tropospheric delay](https://gssc.esa.int/navipedia/index.php/Tropospheric_Delay){:newtab}, we estimate a common delay in the vertical direction and scale it according to each satellite’s elevation. Both estimators also assume we have precise satellite clock info.
The [factor guide](https://borglab.github.io/gtsam/undifferencedgnssfactors/){:newtab} describes these variables, and the [positioning notebook](https://borglab.github.io/gtsam/rtkandpppexample/){:newtab} illustrates their use with real observations.

## Velocity from Doppler

We can estimate the robot’s velocity from the [Doppler shift](https://gssc.esa.int/navipedia/index.php/GNSS_Basic_Observables#Doppler_shift){:newtab} of the satellite signals.
For example, as a satellite approaches the receiver, the received frequency exceeds the transmitted frequency by an amount proportional to their closing speed.
Once we account for the satellite’s motion and clock drift, each measurement constrains the component of the robot’s velocity along the line of sight.
A drift in the receiver clock adds the same offset to all measured range rates.

With [`DopplerFactor`](https://borglab.github.io/gtsam/dopplervelocityexample/){:newtab}, we can estimate velocity using the same clock biases that appear in the pseudorange factors.
Dividing the change in bias by the time between observations gives an estimate of clock drift.
Users who only need velocity can take differences between satellites with [`SingleDifferenceDopplerFactor`](https://borglab.github.io/gtsam/singledifferencedopplerexample/){:newtab}.
The common drift cancels in each difference.

<figure>
  <a href="https://borglab.github.io/gtsam/dopplerfactors/" target="_blank" rel="noopener noreferrer"><img src="{{ '/assets/images/gnss-module/DopplerFactor.svg' | relative_url }}" width="49%" alt="DopplerFactor connects velocity and two consecutive receiver clock biases."></a>
  <a href="https://borglab.github.io/gtsam/singledifferencedopplerfactors/" target="_blank" rel="noopener noreferrer"><img src="{{ '/assets/images/gnss-module/SingleDifferenceDopplerFactor.svg' | relative_url }}" width="49%" alt="SingleDifferenceDopplerFactor connects only to velocity."></a>
  <figcaption>The factor on the left connects velocity (pink) to successive clock biases (yellow). The factor on the right depends only on velocity.</figcaption>
</figure>

The basis for [differential positioning](https://gssc.esa.int/navipedia/index.php/DGNSS_Fundamentals){:newtab} is that errors in a satellite’s reported position and clock, as well as delays in the atmosphere, affect nearby receivers in much the same way.

A receiver at a known location can improve the position estimate of a nearby moving receiver, or *rover*.
The basis for [differential positioning](https://gssc.esa.int/navipedia/index.php/DGNSS_Fundamentals){:newtab} is that errors in a satellite’s reported position and clock affect nearby receivers in much the same way.
In the [GTSAM example](https://borglab.github.io/gtsam/differentialpseudorangeexample/){:newtab}, we use observations at the known base station to estimate a correction for each satellite.
We share that correction between the base and rover factors.

Users can also eliminate a shared error by subtracting measurements.
Subtracting the base observation from the rover observation for the same satellite cancels their common satellite error.
Taking differences across satellites cancels the receiver clock term.
Applying both operations gives the [double differences]({% post_url 2026-06-10-rtk-gnss-double-difference %}){:newtab} used in [real-time kinematic (RTK) positioning](https://gssc.esa.int/navipedia/index.php/RTK_Fundamentals){:newtab}.

| | Estimate the clock term | Cancel the clock term |
|---|---|---|
| **Cancel satellite corrections** | [Receiver difference](https://borglab.github.io/gtsam/receiverdifferencegnssfactors/){:newtab} | [Double difference](https://borglab.github.io/gtsam/doubledifferencegnssfactors/){:newtab} |
| **Estimate satellite corrections** | [Differential](https://borglab.github.io/gtsam/differentialgnssfactors/){:newtab} | [Satellite difference](https://borglab.github.io/gtsam/satellitedifferencegnssfactors/){:newtab} |

### Tightly coupled GNSS and inertial navigation

In a tightly coupled differential GPS graph, the pseudorange, carrier phase, and IMU factors **share the same robot poses**.
For each pose, we can predict the antenna position from its mounting location on the robot.
The GNSS factors compare the predicted double differences at that position with the measured ones.
Between successive poses, we integrate accelerometer and gyroscope measurements to constrain changes in position, orientation, and velocity.

<figure>
  <a href="{{ '/assets/images/gnss-module/gnss-imu-outage.svg' | relative_url }}" target="_blank" rel="noopener noreferrer">
    <img src="{{ '/assets/images/gnss-module/gnss-imu-outage.svg' | relative_url }}" width="850" loading="lazy" alt="IMU factors connect poses and velocities before, under, and after a bridge. Pseudorange and carrier phase factors appear only before and after the bridge, with separate ambiguities on either side.">
  </a>
  <figcaption>GNSS outage under a bridge. Each IMU factor connects successive poses (X) and velocities (v) to a bias (b) assumed constant over this interval. The red squares represent pseudorange factors and the blue squares represent carrier phase factors. Each green circle groups the ambiguities for the tracked signals. <a href="{{ '/assets/images/gnss-module/gnss-imu-outage.fgz' | relative_url }}" target="_blank" rel="noopener noreferrer">FGZ source</a></figcaption>
</figure>

The IMU measurements still constrain the robot’s motion when the bridge blocks all satellite signals.
In the middle column of the graph, the pose and velocity connect to IMU factors on either side of the outage.
By smoothing over the entire trajectory, we can use satellite observations taken after the robot emerges to refine the estimated path under the bridge.

A loss of lock can change the integer ambiguity, so we assign new ambiguity variables to the signals the receiver reacquires.
For a brief interruption on an individual signal, the receiver may report the time of a [cycle slip](https://gssc.esa.int/navipedia/index.php/Carrier_Phase_Cycle-Slip_Detection){:newtab} without knowing how many cycles it missed.
In the [ambiguity tracking example](https://borglab.github.io/gtsam/gnssambiguitytrackingexample/){:newtab}, we use [`AmbiguityGraph`](https://borglab.github.io/gtsam/ambiguitygraph/){:newtab} to estimate the jump while other signals remain in lock.

As an aside: IMUs can help tremendously in loosely coupled (`GpsFactor`) settings as well.

## Simulation and multi-receiver navigation

With [`GnssScenarioRunner`](https://borglab.github.io/gtsam/gnssscenarioexample/){:newtab}, users can vary antenna placement and signal availability while keeping the robot’s trajectory fixed.
In our [dual-antenna example](https://borglab.github.io/gtsam/dualantennagnssexample/){:newtab}, we use the difference in carrier phase between antennas to [estimate the vehicle’s heading](https://gssc.esa.int/navipedia/index.php/Attitude_Determination){:newtab}.
For example, a signal arriving from the left reaches the left antenna slightly earlier than the right.
As the vehicle turns to face the satellite, the signal reaches both antennas at nearly the same time.
The example draws on [Yoder and Humphreys’ work on tightly coupled GNSS and inertial navigation](https://radionavlab.ae.utexas.edu/low-cost-inertial-aiding-for-deep-urban-tightly-coupled-multi-antenna-precise-gnss/){:newtab}.

In the [multi-rover simulation](https://borglab.github.io/gtsam/multirovergnssexample/){:newtab}, the robots estimate their relative positions much more precisely than their absolute positions, even without a surveyed base station. Any position error common to all the rovers cancels when we subtract their positions. For example, shifting all the paths in the figure east by the same amount changes every absolute position but preserves the distance and direction between each pair of rovers. Note that the simulation leaves out multipath and delays that differ between receiver brands.

<figure>
  <a href="https://borglab.github.io/gtsam/multirovergnssexample/" target="_blank" rel="noopener noreferrer">
    <img src="{{ '/assets/images/gnss-module/multi-rover.png' | relative_url }}" width="1125" height="656" loading="lazy" alt="Simulated rover paths and the changing distances between pairs of rovers.">
  </a>
  <figcaption>The dots mark the rovers at the same instant. The dashed lines connect the pairs whose separations we plot on the right.</figcaption>
</figure>

Adding an IMU to each rover improved the relative position estimates in our simulations, with little change in absolute position error.
The [multi-rover notebook](https://borglab.github.io/gtsam/multirovergnssexample/){:newtab} compares the same simulated drives with and without inertial measurements, so users can examine the effect of tight coupling on each estimate.
