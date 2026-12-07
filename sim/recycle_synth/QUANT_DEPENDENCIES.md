# 양자화 실험 의존성 분리 설치 계획 (2026-12-03)

사용자명시승인:accelerate/bitsandbytes공식wheel합계500MiB이하,프로젝트별도폴더target설치만.
기존IsaacLab/Torch/Transformers/system변경·새모델다운로드미포함. 추가의존필요시그작업만보류.

## 현재환경/고정wheel

Python3.12.3/x86_64/glibc2.39,torch2.11.0+cu130,Transformers5.10.4,NumPy2.3.1,
packaging26.0/psutil5.9.8/PyYAML6.0.3/HF-hub1.16.1/safetensors.8.0.
공식PyPI JSON과환경metadata는artifacts/quantization_v1/metadata/에보존했다.

- bitsandbytes0.50.2,py3-none-manylinux_2_24_x86_64.whl,43,139,553B,
  SHA25655348a9a4a21bfd99cf8c7b32fe67b4030ae5c2a05738e03c1747f65fa6ec283.
  requiresPython>=3.10/torch>=2.4,<3/numpy>=1.17/packaging>=20.9는현재설치로충족.
- accelerate1.16.0,py3-none-any.whl,389,390B,
  SHA256180885b6d7b05a19dc2dd6f722c5ce930f615e81e9e5f79d3ca910ddb9e6859e.
  requiresPython>=3.11,torch>=2.6,numpy/packaging/psutil/pyyaml/HFhub>=.21/safetensors>=.4.3충족.
- 합계43,528,943B(약41.51MiB),승인500MiB이내. extras(test/dev/benchmark/docs)는설치하지않는다.
  bnb테스트extra의transformers<5는런타임강제조건이아니지만현재5.10.4실제통합호환성은별도확인해야한다.

공식[bitsandbytes설치가이드](https://huggingface.co/docs/bitsandbytes/installation)는
Linuxx86_64/CUDA13.0~13.2에서sm120타깃과glibc최소2.24를제시한다.
RTX5060/CUDA13환경의실행가능성근거이지실제커널성공/SmolVLM정확도보장은아니다.
[PyPI bnb](https://pypi.org/project/bitsandbytes/),[PyPI accelerate](https://pypi.org/project/accelerate/).

## 정확한 설치 범위/실패 처리

1. metadata에공개된위2URL/버전/길이/SHA만manifest로고정,files.pythonhosted.org HTTPS만허용.
   wheels/새파일에스트리밍총량500MiB하드제한,각크기/SHA/ZIP경로검사. sdist/빌드/Git URL없음.
2. target는artifacts/quantization_v1/deps(새폴더)만. 현재venv는그대로두고,
   기존venv Python의pip --no-index --no-deps --no-cache-dir --disable-pip-version-check --target로
   로컬2wheel만설치. deps가이미존재하면덮어쓰기안함.
3. extras/의존성자동해결/다른패키지다운로드없음. 설치후target metadata로버전·파일목록확인,
   기존venv의Torch/Transformers/라이브러리metadata버전이불변인지검사한다.
4. 이번설치확인에는GPU/BNB커널·모델import/추론없음. 프로젝트전용PYTHONPATH로실행할별도후속실험에서만사용.
   평소쉘환경/서비스/.bashrc/PATH/기존모델은수정하지않는다.
5. 로그/PID/실패상태보존. 실패시환경교체/추가의존설치/버전변경자동시도금지.
   롤백은새deps경로를사용하지않는것이며기존venv에pip uninstall하지않는다.

## 후속 경량화 실험 계획(아직 실행전)

- 같은GPU신원관문/검증된RustDesk상주만허용/한번에GPU모델1개·렌더와학습병행금지.
- 먼저작은공식BNB커널의지원여부/유한값을확인하는명시실험을검토. 실패하면중단하고원인기록.
- cachedSmolVLM을int8로3train진단조건에만적재해memory·latency·featurecosine/차이·기존head출력일관성을
  FP16과대조할구체계획을별도검토한다. 4bit나재학습/val재평가로자동확대안함.
- 더큰절감후보는캐시작은LLM/문맥·상주방식비교이나한국어/JSON·취소/확인회귀가필요하며별도고정목록으로평가.
- 실제특징이바뀌면동일차원이어도VLAΔhead호환성을보장하지않음. 운영모델교체안함.
