# Installation & Vendordeps

Choose **one** vendordep manifest matching your robot's command architecture (located under `vendordeps/`):

- **Pure State-Machine (No Commands):** `vendordeps/yapl_core.json`
- **WPILib Commands v2:** `vendordeps/yapl_commands2.json`
- **WPILib Commands v3:** `vendordeps/yapl_commands3.json`

`yapl_commands2.json` and `yapl_commands3.json` declare mutual `conflictsWith` rules so both cannot be installed simultaneously.

## Local Development (`mavenLocal()`)
```bash
./gradlew publishToMavenLocal
```
