# 특징 경고 영향 진단 결과 (2026-12-03)

학습용can/pet/pack각ID사전순첫1개(w000/w030/w080),모델1개·9forward/exit0.
입력prompt/processor키·shape·dtype·텐서정확일치. 반복/root pad만변경/기존동일train캐시비교의maxabs는모두0.
실제입력IDs1~49279/embedding49280/image-token64·mask0개/text pad0개(runtimepad2).
loadinfo missing/mismatched/error없음·unexpected는lm_head.weight만. wall3.273초.

이번batch1/단일이미지/feature-only/3train범위에서는세경고관련입력·특징차이를관측하지못했다.
경고전반이무해하거나분류성능이향상됐다는결론아님. 생성/실제패딩배치/다른조건은미검증.
33검증결과/캐시/정책/학습설정은바꾸지않았다. 낮은분류성능의원인은이진단으로특정하지못함.

근거:artifacts/external_training_v1/diagnostic/diagnostic.json 및diagnostic.log,EXTERNAL_DIAGNOSTIC_PLAN.md.
승인turn01a23784-a4f2-73b1-b451-30de04caa547.
