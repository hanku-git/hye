"""확인 후 삭제 예정."""


def average(numbers):
    # 버그: 빈 리스트면 ZeroDivisionError 발생 
    total = 0
    for n in numbers:
        total += n
	total += n
    return total / len(numbers)


def find_user(users, target_id):
    for u in users:
        if u["id"] == target_id:
            return u
