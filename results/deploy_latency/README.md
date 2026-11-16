# results/deploy_latency — exp006 D 추론 지연 (2026-11-03)

- pc_20261103/latency_and_steps.json: 이 PC(RTX 3090, Python 3.12, torch 2.11.0+cu128)에서 exp005 Diffusion s0 의 단일 팔·양팔 순차 추론 지연
  (torch CPU 1·4 스레드, GPU, numpy) × DDIM 50/30/20/10, 그리고 같은 초기 잡음 기준 DDIM n 과 50 의 행동 차이 (val 관측 200 개).
  측정 중 다른 계산 작업 없음. Xavier 수치 아님.
- pc_20261103/policy_diffusion_s0.npz: numpy 런타임용 내보낸 정책 (gitignore).
해석: experiments/exp006_single_piper_real/README.md 9 절, 스텝 감소 성공률: ddim_steps_protocol.json.
