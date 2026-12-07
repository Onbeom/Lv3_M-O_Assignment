"""ROS-free owner-specific Nav2 action lifecycle. Sending STOP is not terminal/zero evidence."""
import uuid


def goal_hex(value):
    if hasattr(value,'goal_id'):value=value.goal_id
    if hasattr(value,'uuid'):value=value.uuid
    if isinstance(value,str):return uuid.UUID(value).hex
    return bytes(value).hex()


class GoalLedger:
    def __init__(self,goal_id=None):
        self.goal_id=goal_id or uuid.uuid4().hex
        self.pending_future=self.handle=self.result_future=self.cancel_future=None
        self.state='idle';self.cancel_requested=False;self.cancel_accepted=False
        self.terminal_status=None;self.zero_confirmed=False;self.error=None
        self.response_processed=False

    def bind(self,future):
        if self.state!='idle':raise RuntimeError('goal transaction already exists')
        self.pending_future=future;self.state='request_pending'
        future.add_done_callback(self._response)

    def _response(self,future):
        if self.response_processed:return
        self.response_processed=True
        try:
            handle=future.result()
            if handle is None:raise RuntimeError('empty goal response')
            if not handle.accepted:
                self.state='rejected';return
            if goal_hex(handle.goal_id)!=self.goal_id:
                raise RuntimeError('goal_uuid_mismatch_do_not_cancel_foreign_goal')
            self.handle=handle;self.state='accepted'
            try:
                self.result_future=handle.get_result_async()
                self.result_future.add_done_callback(self._result)
            except Exception as exc:self.unconfirmed('result_request_error:'+repr(exc))
            if self.cancel_requested and not self.terminal_known:self._issue_cancel()
        except Exception as exc:self.unconfirmed('acceptance_error:'+repr(exc))

    def _result(self,future):
        try:
            status=future.result().status
            if status not in (4,5,6):raise RuntimeError('nonterminal result')
            self.terminal_status=status;self.state='terminal'
        except Exception as exc:self.unconfirmed('terminal_result_error:'+repr(exc))

    def cancel(self):
        self.cancel_requested=True
        if self.handle is not None and not self.terminal_known:self._issue_cancel()

    def _issue_cancel(self):
        if self.cancel_future is not None:return
        try:
            self.state='cancel_pending'
            self.cancel_future=self.handle.cancel_goal_async()
            self.cancel_future.add_done_callback(self._cancel_response)
        except Exception as exc:self.unconfirmed('cancel_request_error:'+repr(exc))

    def _cancel_response(self,future):
        try:
            response=future.result()
            matches=[x for x in response.goals_canceling if goal_hex(x.goal_id)==self.goal_id]
            self.cancel_accepted=response.return_code==0 and len(matches)==1
            if not self.cancel_accepted and not self.terminal_known:
                self.unconfirmed('cancel_rejected_or_wrong_goal')
        except Exception as exc:self.unconfirmed('cancel_response_error:'+repr(exc))

    def unconfirmed(self,reason):
        # Keep futures/UUID/handle. A response arriving later still invokes the cancellation callback.
        self.error=reason
        if not self.terminal_known:self.state='unconfirmed'

    @property
    def terminal_known(self):return self.state=='rejected' or self.terminal_status in (4,5,6)

    @property
    def stopped(self):return self.terminal_known and self.zero_confirmed
