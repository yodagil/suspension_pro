# carsim_fullcar 조향 명령각 4° 추가 150조건

기존 1,200조건을 보존하고 속도 50~100 km/h의 6조건 × 마찰계수 0.9~0.5의 5조건 × 원래 마모 5패턴을 추가합니다. 새 JobID는 **1201~1350**, 각 마모의 추가 ConditionID는 1~30입니다. 통합 마모별 번호는 241~270입니다.

원래 34상태 HMC 모델·보정·타이어/댐퍼 데이터·C++ 커널과 원본 MEX 바이트를 그대로 사용합니다. 격자 61×121, 적분 0.5ms·관측 1ms, 5초/10초 및 종단 1초의 7채널 판정은 이전 배치와 같습니다. 정적 H는 각 조건의 실제 전륜 트림 조향각으로 계산합니다.

`case_index.json`, `preparation_report.json`, `setup_validation.json`에 입력·출처·엔진 검증을 기록합니다. 실시간 진행률은 `shards/steer40_1201_1350/progress.json`을 확인하세요. MAT·PNG·sidecar는 조건별 검증 후 매 조건 main에 게시합니다. 완료 후 150개 전용 LUT·QC와 [1,350조건 통합 결과](../carsim_fullcar_1350/README.md)를 만듭니다.

동일한 컨텍스트와 원본 MEX가 있는 검증된 GNU Octave 10.3.0 환경에서 실행합니다.

```bash
python stable_region/code_steer40/run_steer40_batch.py --runtime-wrapper /workspace/work/octave-runtime/run-in-env.sh --octave octave-cli --skip-prepare --start-id 1201 --end-id 1350 --shard-name steer40_1201_1350 --publish-branch main --publish-every 1 --finalize-extension
```

이는 유한 시간 영역입니다. 기존 정책대로 자체 트림이 H 밖이면 주 영역은 빈 것으로 정의하며 계산하지 않은 보조 진단은 미지수로 보존합니다.
