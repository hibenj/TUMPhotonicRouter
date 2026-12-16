"""The rounds of the claim: match, route the claimed nets again, match again.

A matching that fails for lack of room names a claim (`plm/room_claim.py`):
the nets that would have to lie differently for one comb to fit. This
module holds the rules of the loop that acts on it, and nothing of the
routing: `match_with_room_claims` is given the matching and the reroute as
callables (the routing stage owns both, `routing/api.py`) and decides when
a round is made, when the loop ends and which failure the run ends by.

The rules. The first matching is the matching as it is without a claim.
When it fails and names a claim, the claim's nets are ripped up and routed
again together (one round) and the lengths are matched again from scratch.
A round must lower the number of unmet requirements; the loop ends

* matched, when a matching passes;
* when the failure that is left names no claim, a claim of more nets than
  one claim may take, or the routing refuses a reroute (crossings on);
* when the bound of rounds is reached;
* when a round's batch does not route every net, when every net comes back
  on the line it had (the matching would be the same and is not run), or
  when the matching after it leaves as many requirements unmet as before
  or more.

A matching after a round that raises another error than a failed matching
(a group that cannot be closed on the grid) ends the run by that error,
as it would in the first matching; the paragraph of the rounds is added
to its text.

What a failed round leaves: the run ends by the failure of the last
matching that was not worse than the one before it (the first matching
when no round lowered the count), with its analysis, its report and its
claim, and with the rounds added to its text. Nothing is restored: the
routing session then holds the routes of the failed round (or, after a
batch that did not route, fewer routes), which is why the run ends there
and draws no layout.
"""

from __future__ import annotations

import logging
from collections.abc import Callable
from dataclasses import dataclass
from typing import TypedDict, TypeVar, cast

from photonic_router.plm.matching_failure import MatchingFailedError
from photonic_router.plm.room_claim import MAX_CLAIM_NETS, ClaimedRequirementInfo, RoomClaim
from photonic_router.records.route_types import MAX_PATH_LENGTH_CLAIM_ROUNDS

_LOGGER = logging.getLogger(__name__)

_Matched = TypeVar("_Matched")

#: how a round ended
MATCHED = "matched"
LOWERED = "lowered"
NOT_LOWERED = "not_lowered"
LINES_UNCHANGED = "lines_unchanged"
BATCH_NOT_ROUTED = "batch_not_routed"
MATCHING_RAISED = "matching_raised"
#: why no round was made for the failure that is left
NO_CLAIM = "no_claim"
OVER_NET_BOUND = "over_net_bound"
REFUSED = "refused"
ROUND_BOUND = "round_bound"


class ReroutedNetInfo(TypedDict):
    """`ReroutedNet` as the report writes it; lengths in um."""

    net_name: str
    before_um: float
    after_um: float | None
    moved: bool


class ClaimRoundInfo(TypedDict):
    """`ClaimRound` as the report writes it."""

    round: int
    nets: list[ReroutedNetInfo]
    requirements: list[ClaimedRequirementInfo]
    unmet_before: int
    unmet_after: int | None
    end: str
    batch_failure: str | None


class ClaimRoundsInfo(TypedDict):
    """`ClaimRounds` as the entry `room_claims` of the path-length analysis."""

    max_rounds: int
    rounds: list[ClaimRoundInfo]
    matched: bool
    stop: str | None
    stop_text: str | None


@dataclass(frozen=True)
class ReroutedNet:
    """One net of a claim: its routed length before and after the round's batch.

    ``after_um`` is None when the batch did not route every net (the net is
    then ripped up). ``moved`` says whether its centre line changed; a net
    can come back with the same length on another line.
    """

    net_name: str
    before_um: float
    after_um: float | None
    moved: bool

    def text(self) -> str:
        """The net with its two lengths in words."""
        if self.after_um is None:
            return f"{self.net_name} ({self.before_um:.3f} um, not routed again)"
        same = "" if self.moved else ", the same line"
        return f"{self.net_name} ({self.before_um:.3f} -> {self.after_um:.3f} um{same})"


@dataclass(frozen=True)
class RerouteReport:
    """What the routing answers to one claim.

    ``routed`` is False when the batch did not route every net;
    ``failure`` then holds the routing's words for it.
    """

    routed: bool
    nets: tuple[ReroutedNet, ...]
    failure: str | None = None


@dataclass(frozen=True)
class ClaimRound:
    """One round: the claim, what the batch did with its nets, and how the round ended.

    ``unmet_after`` is None when no matching was run after the batch.
    """

    index: int
    claim: RoomClaim
    nets: tuple[ReroutedNet, ...]
    unmet_before: int
    unmet_after: int | None
    end: str
    batch_failure: str | None = None

    def end_text(self) -> str:
        """How the round ended, in words."""
        if self.end == MATCHED:
            return "the matching then passed"
        if self.end == LOWERED:
            return f"unmet requirements {self.unmet_before} -> {self.unmet_after}"
        if self.end == NOT_LOWERED:
            return f"unmet requirements {self.unmet_before} -> {self.unmet_after}, not fewer"
        if self.end == LINES_UNCHANGED:
            return "every net came back on the line it had, so the matching was not run again"
        if self.end == MATCHING_RAISED:
            return "the matching after it ended by the error above"
        return f"the batch did not route every net ({self.batch_failure})"

    def text(self) -> str:
        """The round in one line."""
        return (
            f"round {self.index}: {len(self.nets)} net(s) routed again for "
            f"{len(self.claim.requirements)} requirement(s) without room: "
            f"{', '.join(net.text() for net in self.nets)}; {self.end_text()}"
        )

    def to_info_dict(self) -> ClaimRoundInfo:
        """The round as a dict for the report."""
        return {
            "round": self.index,
            "nets": [
                {
                    "net_name": net.net_name,
                    "before_um": float(net.before_um),
                    "after_um": None if net.after_um is None else float(net.after_um),
                    "moved": net.moved,
                }
                for net in self.nets
            ],
            "requirements": self.claim.to_info_dict()["requirements"],
            "unmet_before": self.unmet_before,
            "unmet_after": self.unmet_after,
            "end": self.end,
            "batch_failure": self.batch_failure,
        }


@dataclass(frozen=True)
class ClaimRounds:
    """The rounds a matching made, and why none followed the last one.

    ``stop`` is None when the last round ended matched. A round that ended
    the loop itself (`NOT_LOWERED`, `LINES_UNCHANGED`, `BATCH_NOT_ROUTED`)
    is the stop, and its own text says why. Otherwise ``stop`` says why
    the failure that was left got no round (`NO_CLAIM`, `OVER_NET_BOUND`,
    `REFUSED`, `ROUND_BOUND`), and ``stop_text`` says it in words.
    """

    max_rounds: int
    rounds: tuple[ClaimRound, ...]
    stop: str | None
    stop_text: str | None = None

    @property
    def matched(self) -> bool:
        """Whether the last round ended with a matching that passed."""
        return bool(self.rounds) and self.rounds[-1].end == MATCHED

    @property
    def state_differs_from_the_report(self) -> bool:
        """Whether the routes of the session are no longer those the reported matching read."""
        return bool(self.rounds) and self.rounds[-1].end in (NOT_LOWERED, BATCH_NOT_ROUTED)

    @property
    def ended_by_another_error(self) -> bool:
        """Whether the matching after the last round raised an error that is no failed matching."""
        return bool(self.rounds) and self.rounds[-1].end == MATCHING_RAISED

    def text_lines(self) -> list[str]:
        """The paragraph the text of a failed matching gets, one line per entry."""
        made = (
            f"{len(self.rounds)} round(s) ripped up nets and routed them again to make room."
            if self.rounds
            else "no round was made."
        )
        lines = [f"  Room claims (--path-length-claim-rounds {self.max_rounds}): {made}"]
        lines.extend(f"  - {one.text()}" for one in self.rounds)
        if self.stop_text is not None:
            lines.append(f"  No further round: {self.stop_text}.")
        if self.ended_by_another_error:
            lines.append(
                "  The error is of the matching on the routes after round "
                f"{len(self.rounds)}, not of the first routing."
            )
        if self.state_differs_from_the_report:
            lines.append(
                f"  What this text reports is the matching before round {len(self.rounds)}; "
                "the routes of that round are not kept, because the run ends here."
            )
        return lines

    def to_info_dict(self) -> ClaimRoundsInfo:
        """The rounds as the entry `room_claims` of the path-length analysis."""
        return {
            "max_rounds": self.max_rounds,
            "rounds": [made.to_info_dict() for made in self.rounds],
            "matched": self.matched,
            "stop": self.stop,
            "stop_text": self.stop_text,
        }


def _why_no_round(
    claim: RoomClaim | None, refusal: str | None, rounds_made: int, max_rounds: int
) -> tuple[str, str] | None:
    """Why the failure that is left gets no round, as (stop, words); None when it gets one."""
    if claim is None:
        return NO_CLAIM, (
            "the matching that is left names no requirement without room for one comb on every way"
        )
    if not claim.within_bound:
        return OVER_NET_BOUND, (
            f"the claim names {len(claim.edges)} nets, more than the {MAX_CLAIM_NETS} one "
            "claim may take"
        )
    if refusal is not None:
        return REFUSED, refusal
    if rounds_made >= max_rounds:
        return ROUND_BOUND, f"the bound of {max_rounds} round(s) is reached"
    return None


def _one_round(
    match: Callable[[], _Matched],
    reroute: Callable[[RoomClaim], RerouteReport],
    left: MatchingFailedError,
    rounds: list[ClaimRound],
    max_rounds: int,
) -> tuple[ClaimRound, _Matched | None, MatchingFailedError | None]:
    """Make one round for the claim of `left`; the round, and what the matching after it gave.

    The round is added to `rounds` and logged. The second value is the
    result of a matching that passed, the third the failure of one that
    did not; both are None when no matching was run.

    Raises:
        Exception: the matching after the reroute raised an error that is
            no failed matching (a group that cannot be closed on the grid,
            a defect). It ends the run as it would in the first matching,
            with its class; the paragraph of the rounds is added to its
            text, so that it says that nets were routed again.
    """
    claim = left.room_claim
    assert claim is not None  # `_why_no_round` answered for None
    answer = reroute(claim)

    def ended(after: int | None, end: str) -> ClaimRound:
        made = ClaimRound(
            len(rounds) + 1, claim, answer.nets, left.unmet_count, after, end, answer.failure
        )
        rounds.append(made)
        _LOGGER.info(f"      - Room claim {made.text()}")
        return made

    if not answer.routed:
        return ended(None, BATCH_NOT_ROUTED), None, None
    if not any(net.moved for net in answer.nets):
        return ended(None, LINES_UNCHANGED), None, None
    try:
        result = match()
    except MatchingFailedError as later:
        lowered = later.unmet_count < left.unmet_count
        return ended(later.unmet_count, LOWERED if lowered else NOT_LOWERED), None, later
    except Exception as error:
        ended(None, MATCHING_RAISED)
        said = ClaimRounds(max_rounds, tuple(rounds), MATCHING_RAISED).text_lines()
        head = str(error.args[0]) if error.args else type(error).__name__
        error.args = ("\n".join([head, *said]), *error.args[1:])
        raise
    return ended(0, MATCHED), result, None


def match_with_room_claims(
    match: Callable[[], _Matched],
    reroute: Callable[[RoomClaim], RerouteReport],
    *,
    max_rounds: int,
    refusal: str | None = None,
) -> tuple[_Matched, ClaimRounds | None]:
    """Match; while the matching fails for lack of room, route its claim again and match again.

    The rules are in the module's text. ``match`` runs one matching on the
    routes as they are and raises `MatchingFailedError` when it fails;
    ``reroute`` rips up the nets of a claim, routes them again and says
    what came of it. ``refusal`` is the routing's reason not to reroute at
    all (None: it does). With ``max_rounds`` at 0 this is ``match()`` and
    nothing else.

    Returns what the passing matching returned, and the rounds (None when
    the first matching passed).

    Raises:
        MatchingFailedError: the failure the run ends by (the module's
            text says which). Its `claim_rounds` holds the rounds and why
            none followed; it stays None with ``max_rounds`` at 0 and for
            a first failure that names no claim.
    """
    max_rounds = min(int(max_rounds), MAX_PATH_LENGTH_CLAIM_ROUNDS)
    if max_rounds <= 0:
        return match(), None
    try:
        return match(), None
    except MatchingFailedError as failure:
        left = failure
    rounds: list[ClaimRound] = []
    stop_text: str | None
    while True:
        no_round = _why_no_round(left.room_claim, refusal, len(rounds), max_rounds)
        if no_round is not None:
            stop, stop_text = no_round
            break
        ended, result, later = _one_round(match, reroute, left, rounds, max_rounds)
        if ended.end == MATCHED:
            return cast("_Matched", result), ClaimRounds(max_rounds, tuple(rounds), None)
        if ended.end != LOWERED or later is None:
            stop, stop_text = ended.end, None
            break
        left = later
    if rounds or stop != NO_CLAIM:
        if stop_text is not None:
            _LOGGER.info(f"      - Room claim: no further round: {stop_text}")
        left.claim_rounds = ClaimRounds(max_rounds, tuple(rounds), stop, stop_text)
    raise left
