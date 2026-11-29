from ..model import CheckResult, CheckStatus


class SafetyClient:
    """The transport owns protocol details and existing admission semantics.

    No rearm or authorization is requested automatically. Stop is explicitly
    called before session-owned cleanup on runtime failures.
    """
    def __init__(self, transport=None):
        self.transport = transport

    def request(self, operation, **arguments):
        if operation not in {"query", "rearm", "authorize", "stop"}:
            raise ValueError("Unknown existing safety operation")
        if self.transport is None:
            return CheckResult("safety_" + operation, CheckStatus.SKIP, "NOT_AVAILABLE: existing safety adapter not connected")
        result = self.transport(operation, arguments)
        if not isinstance(result, CheckResult):
            raise TypeError("Safety transport must return a structured CheckResult")
        return result

    def stop(self, reason):
        return self.request("stop", reason=reason)
