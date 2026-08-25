# FastSim Control Source SPI

This small, dependency-free distribution defines the immutable observation-view and
control-intent values shared by Model and Teleop subcomponents. It contains no FastSim
Core authority, simulator adapter, numerical runtime, network client, or device SDK.

Subcomponents emit `ControlIntentBatch`; only their owning FastSim Host may validate and
lower those intents through the Control Producer Kit into canonical control chunks.
