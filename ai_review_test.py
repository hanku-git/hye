"""AI 코드리뷰 워크플로 테스트용 임시 파일. 확인 후 삭제 예정."""


def average(numbers):
    # 의도적 버그: 빈 리스트면 ZeroDivisionError 발생 (AI가 잡아내는지 테스트)
    total = 0
    for n in numbers:
        total += n
    return total / len(numbers)


def find_user(users, target_id):
    # 의도적 버그: '==' 대신 '='를 쓰면 SyntaxError 지만,
    # 여기선 매칭 실패 시 None 반환 처리가 빠져 있음
    for u in users:
        if u["id"] == target_id:
            return u
