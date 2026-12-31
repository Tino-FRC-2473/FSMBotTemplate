# Autonomous

This template does not include an autonomous routine or auto chooser. In autonomous mode,
the drivetrain commands zero speed; teleop and mechanism lifecycle behavior are unchanged.

To add autonomous behavior, choose and configure a compatible autonomous library for the
WPILib version in `vendordeps`, then add its drivetrain integration and mode lifecycle before
enabling any autonomous movement. Test at low speed with the robot secured.
