"""12-07 낙하·전원 재투입 뒤 시작값에서 v13m 펴기 경로의 충돌 계산(PC만). comp_sweep_ca3의 시작값만 바꿔 그대로 돌린다."""
import comp_sweep_ca3 as C
C.EXTRA_STARTS = {'after_drop_20261207': [3501, 945, 3557, 2374]}
if __name__ == '__main__':
    C.main()
