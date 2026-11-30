# Pinpoint offsets — BioBuzz

Measurements are relative to the robot's geometric center (the Pinpoint tracking point), using the underside view. The user clarified that **both pods are behind the geometric center** along the robot's longitudinal axis.

- Forward/X pod: lateral coordinate Y = -151.650 mm; its longitudinal coordinate is not used for the Pinpoint X offset.
- Strafe/Y pod: longitudinal coordinate X = -81.300 mm (behind center); its lateral coordinate is not used for the Pinpoint Y offset.

The resulting Pinpoint values currently entered in the project are:

- `xPodOffset = -151.650 mm` — lateral position of the forward pod.
- `yPodOffset = -81.300 mm` — forward/back position of the strafe pod; negative means behind the tracking center.

Pedro stores these values in inches, so `Constants.java` converts mm to inches. The legacy `MecanumDrive.java` configures the same values in millimeters.

**Calibration status:** the longitudinal sign of `yPodOffset` now reflects the user's correction that both pods are behind center. The lateral sign of `xPodOffset` still must be checked against the robot's left/right convention because the drawing was viewed from underneath. Run Pinpoint AutoTune to verify both encoder directions and the final offset signs. Also confirm the physical pod model (4-Bar vs Swing Arm). `PINPOINT_TUNED` therefore remains `false`.
