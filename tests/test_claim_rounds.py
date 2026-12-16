"""The rules of the loop that acts on a room claim (`plm/claim_rounds.py`), without a router.

The matching and the reroute are stand-ins: a matching is a number of
unmet requirements (0 passes), a reroute says whether its batch routed and
whether a line moved.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from photonic_router.plm import claim_rounds
from photonic_router.plm.claim_rounds import ReroutedNet, RerouteReport, match_with_room_claims
from photonic_router.plm.matching_failure import MatchingFailedError
from photonic_router.plm.room_claim import MAX_CLAIM_NETS, RoomClaim
from photonic_router.records import fallbacks
from photonic_router.routing import api as routing_api
from photonic_router.routing.reroute import RerouteOutcome
from photonic_router.routing.session import RouteNetsRustSession

from tests.fixtures.path_length import edge_key, meander_report


def _claim(nets: int = 2) -> RoomClaim:
    return RoomClaim(
        requirements=(),
        edges=tuple(edge_key(f"n{index}", f"a,o{index}", f"b,i{index}") for index in range(nets)),
    )


class _Run:
    """Matchings that leave the given numbers unmet, one after the other, and a reroute."""

    def __init__(
        self,
        unmet: list[int],
        *,
        claims: bool = True,
        moved: bool = True,
        routed: bool = True,
        nets: int = 2,
    ) -> None:
        self.unmet, self.claims, self.moved, self.routed, self.nets = (
            list(unmet),
            claims,
            moved,
            routed,
            nets,
        )
        self.failures: list[MatchingFailedError] = []
        self.reroutes = 0

    def match(self) -> str:
        count = self.unmet[len(self.failures)]
        if count == 0:
            return "matched"
        failure = MatchingFailedError(
            f"{count} unmet",
            analysis_info={},
            meander_report=meander_report([]),
            room_claim=_claim(self.nets) if self.claims else None,
            unmet_count=count,
        )
        self.failures.append(failure)
        raise failure

    def reroute(self, claim: RoomClaim) -> RerouteReport:
        self.reroutes += 1
        after = 90.0 if self.routed else None
        return RerouteReport(
            routed=self.routed,
            nets=tuple(
                ReroutedNet(edge.net_name, 100.0, after, self.moved) for edge in claim.edges
            ),
            failure=None if self.routed else "status 'failed', failed net id 1",
        )

    def ended_by(self, max_rounds: int = 3, refusal: str | None = None) -> MatchingFailedError:
        with pytest.raises(MatchingFailedError) as ended:
            match_with_room_claims(self.match, self.reroute, max_rounds=max_rounds, refusal=refusal)
        return ended.value


def test_at_zero_rounds_the_first_failure_ends_the_run_as_it_is() -> None:
    run = _Run([1, 0])

    failure = run.ended_by(max_rounds=0)

    assert failure is run.failures[0] and run.reroutes == 0
    assert failure.claim_rounds is None and str(failure) == "1 unmet"


def test_a_round_after_which_the_matching_passes_returns_it_with_the_round() -> None:
    run = _Run([1, 0])

    result, rounds = match_with_room_claims(run.match, run.reroute, max_rounds=3)

    assert result == "matched" and run.reroutes == 1
    assert rounds is not None and rounds.matched and rounds.stop is None
    (made,) = rounds.rounds
    assert (made.unmet_before, made.unmet_after, made.end) == (1, 0, claim_rounds.MATCHED)
    assert rounds.to_info_dict()["rounds"][0]["nets"][0] == {
        "net_name": "n0",
        "before_um": 100.0,
        "after_um": 90.0,
        "moved": True,
    }


def test_a_matching_that_passes_at_once_makes_no_round() -> None:
    run = _Run([0])

    assert match_with_room_claims(run.match, run.reroute, max_rounds=3) == ("matched", None)
    assert run.reroutes == 0


@pytest.mark.parametrize("after", [2, 3])
def test_a_round_that_does_not_lower_the_count_ends_the_loop_with_the_failure_before_it(
    after: int,
) -> None:
    run = _Run([3, 2, after, 0])

    failure = run.ended_by()

    # round 1 lowered 3 to 2 and its failure is the one that is left; round 2 did not
    assert failure is run.failures[1] and run.reroutes == 2 and len(run.failures) == 3
    rounds = failure.claim_rounds
    assert rounds is not None and rounds.stop == claim_rounds.NOT_LOWERED
    assert [made.end for made in rounds.rounds] == [claim_rounds.LOWERED, claim_rounds.NOT_LOWERED]
    assert rounds.state_differs_from_the_report
    text = str(failure).splitlines()
    assert text[0] == "2 unmet"
    assert text[1].startswith("  Room claims (--path-length-claim-rounds 3): 2 round(s) ")
    assert text[3].endswith(f"unmet requirements 2 -> {after}, not fewer")
    assert text[4].startswith("  What this text reports is the matching before round 2;")


def test_the_loop_ends_at_the_bound_of_rounds() -> None:
    run = _Run([9, 8, 7, 6, 0])

    failure = run.ended_by(max_rounds=3)

    assert run.reroutes == 3 and failure is run.failures[3]
    assert failure.claim_rounds is not None
    assert failure.claim_rounds.stop == claim_rounds.ROUND_BOUND
    assert "  No further round: the bound of 3 round(s) is reached." in str(failure)
    # a run cannot ask for more rounds than the bound of the setting
    assert _Run([9, 8, 7, 6, 5, 0]).ended_by(max_rounds=7).unmet_count == 6


def test_nets_that_come_back_on_their_lines_end_the_loop_without_another_matching() -> None:
    run = _Run([1, 0], moved=False)

    failure = run.ended_by()

    assert failure is run.failures[0] and run.reroutes == 1 and len(run.failures) == 1
    assert failure.claim_rounds is not None
    assert failure.claim_rounds.stop == claim_rounds.LINES_UNCHANGED
    assert not failure.claim_rounds.state_differs_from_the_report


def test_a_batch_that_does_not_route_ends_the_loop_without_another_matching() -> None:
    run = _Run([1, 0], routed=False)

    failure = run.ended_by()

    assert failure is run.failures[0] and run.reroutes == 1 and len(run.failures) == 1
    assert failure.claim_rounds is not None
    assert failure.claim_rounds.stop == claim_rounds.BATCH_NOT_ROUTED
    assert "n0 (100.000 um, not routed again)" in str(failure)
    assert "the batch did not route every net (status 'failed', failed net id 1)" in str(failure)


def test_a_claim_of_more_nets_than_the_bound_is_not_routed_and_the_text_says_so() -> None:
    run = _Run([1, 0], nets=MAX_CLAIM_NETS + 1)

    failure = run.ended_by()

    assert run.reroutes == 0 and failure.claim_rounds is not None
    assert failure.claim_rounds.stop == claim_rounds.OVER_NET_BOUND
    assert (
        f"  No further round: the claim names {MAX_CLAIM_NETS + 1} nets, more than the "
        f"{MAX_CLAIM_NETS} one claim may take."
    ) in str(failure)
    # exactly the bound is a claim
    assert (
        match_with_room_claims(
            (bounded := _Run([1, 0], nets=MAX_CLAIM_NETS)).match, bounded.reroute, max_rounds=3
        )[0]
        == "matched"
    )


def test_a_routing_that_refuses_gets_no_claim_and_the_reason_is_said(
    caplog: pytest.LogCaptureFixture,
) -> None:
    session = SimpleNamespace(settings=SimpleNamespace(enable_crossings=True))
    refusal = RouteNetsRustSession.why_no_reroute(session)  # type: ignore[arg-type]
    assert refusal is not None and "crossings on" in refusal
    session.settings.enable_crossings = False
    assert RouteNetsRustSession.why_no_reroute(session) is None  # type: ignore[arg-type]
    run = _Run([1, 0])

    with caplog.at_level("INFO", logger=claim_rounds.__name__):
        failure = run.ended_by(refusal=refusal)

    assert run.reroutes == 0 and failure.claim_rounds is not None
    assert failure.claim_rounds.stop == claim_rounds.REFUSED
    assert [record.getMessage().strip() for record in caplog.records] == [
        f"- Room claim: no further round: {refusal}"
    ]
    assert str(failure).splitlines()[1:] == [
        "  Room claims (--path-length-claim-rounds 3): no round was made.",
        f"  No further round: {refusal}.",
    ]


def test_a_batch_of_the_session_that_does_not_route_is_reported_with_the_net_it_stopped_at(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    claim = _claim(2)
    records = [
        SimpleNamespace(
            net_name=edge.net_name,
            source=edge.source,
            target=edge.target,
            net_id=7 + index,
            total_length_um=100.0 + index,
        )
        for index, edge in enumerate(claim.edges)
    ]
    asked: list[list[int]] = []

    def reroute(net_ids: list[int]) -> tuple[RerouteOutcome, None]:
        asked.append(list(net_ids))
        return RerouteOutcome("failed", (), 8, "no route"), None

    fallbacks.reset()
    timings_s: dict[str, float] = {}

    answer, artifacts = routing_api._reroute_a_claim(
        SimpleNamespace(reroute=reroute),  # type: ignore[arg-type]
        claim,
        SimpleNamespace(routed_net_records=records),  # type: ignore[arg-type]
        SimpleNamespace(),  # type: ignore[arg-type]
        timings_s,
    )

    assert asked == [[7, 8]] and artifacts is None and not answer.routed
    assert [(net.net_name, net.before_um, net.after_um) for net in answer.nets] == [
        ("n0", 100.0, None),
        ("n1", 101.0, None),
    ]
    assert answer.failure == "status 'failed', failed net id 8, error 'no route', the net n1"
    # the round is counted where the nets are ripped up, and its time is kept
    assert fallbacks.taken() == {"plm.room_claim": 1}
    assert set(timings_s) == {"path_length_claim_reroute"}
    fallbacks.reset()


def test_a_failure_without_a_claim_ends_the_run_as_it_is() -> None:
    run = _Run([1, 0], claims=False)

    failure = run.ended_by()

    assert run.reroutes == 0 and failure.claim_rounds is None and str(failure) == "1 unmet"
