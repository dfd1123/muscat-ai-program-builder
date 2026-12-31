"""Texts the backend writes itself, by the panel's language."""

TEXTS = {
    "ko": {
        "refused": "요청을 처리할 수 없습니다.",
        "too_long": "응답이 너무 깁니다. 프로그램을 더 작게 나눠 요청하세요.",
        "applied_reply": "프로그램을 반영했습니다.",
        "unfinished": "요청을 끝까지 처리하지 못했어요. 한 번만 다시 말씀해 주세요.",
        "move_robot": "로봇을 원하는 자세로 옮긴 뒤 아래 '현재 자세로'를 눌러 주세요.",
        "build_failed": "프로그램 생성에 반복 실패했습니다. 요구사항을 더 구체적으로 적어주세요.",
        "too_many_turns": "대화 턴이 너무 많습니다. 다시 요청하세요.",
        "cancelled": "요청을 취소했어요.",
        "bad_key": "Anthropic API 키가 올바르지 않습니다. 설정에서 다시 입력하세요.",
        "rate_limit": "요청이 많습니다. 잠시 후 다시 시도하세요.",
        "no_connection": "LLM API에 연결할 수 없습니다. 주소와 네트워크를 확인하세요.",
        "api_error": "LLM API 오류 {status}: {message}",
        "apply_failed": "프로그램 반영 실패",
        "not_applied": "프로그램에 반영하지 못했어요: {why}",
        "open_program_first": "Program 페이지에서 프로그램을 먼저 열어주세요",
        "applied": "프로그램 트리에 반영됨",
        "answer_arrived": "답변이 도착했어요",
    },
    "en": {
        "refused": "This request cannot be processed.",
        "too_long": "The answer is too long. Ask for the program in smaller parts.",
        "applied_reply": "The program has been applied.",
        "unfinished": "The request could not be finished. Please say it once more.",
        "move_robot": "Move the robot to the pose you want, then press 'Use current pose' below.",
        "build_failed": "Building the program failed repeatedly. Please describe what you need in more detail.",
        "too_many_turns": "The conversation took too many turns. Please ask again.",
        "cancelled": "The request was cancelled.",
        "bad_key": "The Anthropic API key is not valid. Enter it again in the settings.",
        "rate_limit": "Too many requests. Try again in a moment.",
        "no_connection": "Cannot reach the LLM API. Check the address and the network.",
        "api_error": "LLM API error {status}: {message}",
        "apply_failed": "Could not apply the program",
        "not_applied": "Could not apply the program: {why}",
        "open_program_first": "Open a program on the Program page first",
        "applied": "Applied to the program tree",
        "answer_arrived": "The answer has arrived",
    },
}


def t(lang: str, key: str, **values) -> str:
    return (TEXTS.get(lang) or TEXTS["en"])[key].format(**values)


if __name__ == "__main__":
    assert TEXTS["ko"].keys() == TEXTS["en"].keys()
    assert t("ja", "api_error", status=500, message="x") == "LLM API error 500: x" and t("ko", "applied") == "프로그램 트리에 반영됨"
