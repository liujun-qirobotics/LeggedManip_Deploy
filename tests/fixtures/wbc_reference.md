# WBC reference trace

`wbc_reference.jsonl` was generated with a legacy offline trace generator from the selected training repository's existing Python helpers, TorchScript `policy.pt`, WBC configuration and MuJoCo MJCF. It contains 200 samples taken every 4 simulation steps, including 50 policy inference ticks. The target command is the legacy keyboard's initial pose and zero velocity. No robot was connected.

The generator runs headless and replaces the legacy wall-clock 3-second policy warm-up with 3 seconds of simulation time. Python MuJoCo 3.11.0 and PyTorch 2.6.0 were used; the former C++ simulation used MuJoCo 3.3.7. Replay feeds the recorded state into both implementations; it validates policy computation, not equality of closed-loop physics across these versions. The offline reference interpreter is not a deployment dependency.

The selected TorchScript SHA-256 is `08cc54b9909630190d94e85c2746f2987741e53bf65867480c3cf8e5128f63fb`; ONNX SHA-256 is `4b22c59e67ccc05a9e28cad3489e87083d4041d323909d96d6dbf00dec5f03cc`. Floating comparison uses atol 1e-5 and rtol 1e-4.

`wbc_vary_reset.jsonl` was generated using MuJoCo 3.3.7: it adds velocity and pose changes and an explicit history/action reset at tick 100. The reset is a test extension; the original interactive script has no equivalent reset path. The same replay thresholds apply.
