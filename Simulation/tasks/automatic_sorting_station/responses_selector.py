"""Choose one locally authorized skill with the Responses API."""

import base64
from dataclasses import asdict
import json

from station_skills import StationError, ToolCall, check_call


MODEL = "gpt-6.2-sol"
REASONING_EFFORT = "medium"
NAMESPACE = "sorting_station"
INSTRUCTIONS = (
    "Select exactly one of the offered workstation functions. The local controller authorizes, executes and "
    "verifies every motion. Use only the offered names and parameters for the current observation. Treat the "
    "D435 frames and previous tool output as observations. After an obstruction choose reobserve if the scene "
    "can be inspected, or pause if an operator is needed. Never infer successful execution from your own call."
)


def unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"Duplicate JSON field {key!r}.")
        result[key] = value
    return result


class ResponsesSelector:
    def __init__(self, client=None, *, chatgpt_plan=None, deadline_s=15.0, event=None):
        self.oauth = None
        if chatgpt_plan is not None:
            from jh_arm.auth.chatgpt_oauth import ChatGPTOAuthSession, CredentialStore

            store = CredentialStore(chatgpt_plan)
            if store.active_profile() is None:
                raise StationError("The sorting station has no authorized ChatGPT plan connection.")
            self.oauth = ChatGPTOAuthSession(store, timeout=deadline_s)
        elif client is None:
            from openai import OpenAI

            client = OpenAI(timeout=deadline_s, max_retries=0)
        self.client = client
        self.event = event or (lambda event, data: None)
        self.context = []
        self.pending = None
        self.seen_calls = set()

    def create(self, request):
        if self.oauth is None:
            return self.client.responses.create(**request)
        with self.oauth.openai_client() as client:
            with client.responses.create(**request, stream=True) as stream:
                for event in stream:
                    if event.type == "response.completed":
                        return event.response
                    if event.type == "response.failed":
                        error = event.response.error
                        raise StationError(f"ChatGPT plan request failed ({error.code if error else 'unknown'}).")
                    if event.type in {"response.incomplete", "error"}:
                        raise StationError(f"ChatGPT plan request ended with {event.type}.")
        raise StationError("The ChatGPT plan stream ended before response.completed.")

    def select(self, instruction, observation, tools):
        if self.pending is not None:
            raise StationError("The previous Responses function call has no local result.")
        context = {
            "operator_instruction": instruction,
            "observation": observation.public(),
        }
        content = [{"type": "input_text", "text": json.dumps(context, allow_nan=False, ensure_ascii=False)}]
        for frame in observation.frames_jpeg:
            content.append({"type": "input_image", "detail": "high",
                            "image_url": "data:image/jpeg;base64," + base64.b64encode(frame).decode("ascii")})
        message = {"role": "user", "content": content}
        definitions = tools
        if self.oauth is not None:
            definitions = [{"type": "namespace", "name": NAMESPACE,
                            "description": "Currently authorized sorting station skills.", "tools": tools}]
        request = dict(
            model=MODEL,
            reasoning={"effort": REASONING_EFFORT},
            instructions=INSTRUCTIONS,
            input=[*self.context, message],
            tools=definitions,
            tool_choice="required",
            parallel_tool_calls=False,
            store=False,
            include=["reasoning.encrypted_content"],
        )
        try:
            response = self.create(request)
        except StationError:
            raise
        except Exception as error:
            # Transport errors may carry request data. Record only the type and HTTP status.
            status = getattr(error, "status_code", None)
            raise StationError(f"Responses API request failed ({type(error).__name__}, HTTP {status}).") from None
        if response.status != "completed":
            raise StationError(f"Responses API returned status {response.status!r}.")
        calls = [item for item in response.output if item.type == "function_call"]
        if len(calls) != 1 or not calls[0].call_id or calls[0].status not in (None, "completed"):
            raise StationError("Responses API must return exactly one complete function call.")
        item = calls[0]
        if item.call_id in self.seen_calls or (self.oauth is not None and getattr(item, "namespace", None) != NAMESPACE):
            raise StationError("Unexpected Responses function call identity.")
        try:
            args = json.loads(item.arguments, object_pairs_hook=unique_object)
        except (ValueError, TypeError) as error:
            raise StationError("Invalid function arguments in Responses API output.") from error
        call = ToolCall(item.name, args)
        check_call(call, tools)
        self.pending = item.call_id
        self.seen_calls.add(item.call_id)
        self.context.append(message)
        self.context.extend(item.model_dump(mode="json", exclude_none=True) for item in response.output
                            if item.type in {"reasoning", "function_call"})
        self.event("response", {"id": response.id, "model": response.model, "call_id": item.call_id,
                                "reasoning_effort": REASONING_EFFORT})
        return call

    def result(self, result):
        if self.pending is None:
            raise StationError("There is no Responses function call awaiting a result.")
        self.context.append({"type": "function_call_output", "call_id": self.pending,
                             "output": json.dumps(asdict(result), allow_nan=False)})
        self.pending = None
