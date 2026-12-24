# Firmware architecture at a glance

The nRF52833 initializes peripheral drivers before enabling the I²C and USB host interfaces. Both transports route port commands through the same registry.

| Path | Current implementation |
| --- | --- |
| Port commands | USB and I²C pass SET payloads to the handler registered for the logical port. The handler validates its fields and returns the number of bytes consumed for USB batches. |
| USB BULK IN | The sender sleeps until a reply or bulk snapshot is ready, an endpoint buffer is released, or USB resumes. Replies wait for a buffer and a credit in the existing FIFO. |
| Telemetry | Drivers publish records by logical port ID. TIMER2 copies the ready records; the USB worker sends the framed snapshot. The host reads the [port schema](telemetry.md#wire-format) when connecting. |
