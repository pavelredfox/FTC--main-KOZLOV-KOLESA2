# FTC Robot Controller base

This Android Studio workspace is based on the official FIRST Tech Challenge
FtcRobotController release v12.0:

- Repository: https://github.com/FIRST-Tech-Challenge/FtcRobotController
- Tag: v12.0
- Commit: e14c2aeb33e84d4ea21697beeea9ac49557be870
- SDK artifacts: org.firstinspires.ftc, version 12.0.0
- Android Gradle Plugin: 8.13.2
- Gradle Wrapper: 9.1.0

The FtcRobotController and TeamCode modules, manifests, resources, wrapper,
shared Gradle scripts, sample OpModes and standard FTC debug signing key come
from that release. Original notices are preserved in LICENSE, doc/legal and
individual files. The included debug key is the public FTC development key,
not a private production signing credential.

The team's robot implementation is in
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/.
Its tests are in TeamCode/src/test/java/org/firstinspires/ftc/teamcode/.
TeamCode adds JUnit 4.13.2 for local regression tests.

FTC Vision and its transitive AprilTag/OpenCV dependencies are resolved through
the official Maven coordinates in build.dependencies.gradle. No manually
downloaded SDK JAR/AAR files or workstation-specific SDK paths are required
in version control. The Android SDK and JDK are development prerequisites.
