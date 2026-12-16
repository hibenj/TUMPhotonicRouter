"""The rules of the loop that acts on a room claim (`plm/claim_rounds.py`), without a router.

The matching and the reroute are stand-ins: a matching is a number of
unmet requirements (0 passes), a reroute says whether its batch routed and
whether a line moved.
"""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from photonic_router.logic_checks import NOTE, Finding, stages
from photonic_router.plm import claim_rounds
from photonic_router.plm.claim_rounds import ReroutedNet, RerouteReport, match_with_room_claims
from photonic_router.plm.matching_failure import MatchingFailedError, unmet_edge_count
from photonic_router.plm.room_claim import MAX_CLAIM_NETS, RoomClaim
from photonic_router.records import fallbacks
from photonic_router.routing import api as routing_api
from photonic_router.routing import session as session_module
from photonic_router.routing import stage_observer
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


def test_an_error_of_the_matching_after_a_round_keeps_its_class_and_says_the_rounds() -> None:
    class GridClosingStandIn(RuntimeError):
        pass

    run = _Run([1])
    matchings = iter([run.match, None])

    def match() -> str:
        first = next(matchings)
        if first is not None:
            return first()
        raise GridClosingStandIn("the group g cannot be closed on the grid")

    with pytest.raises(GridClosingStandIn) as ended:
        match_with_room_claims(match, run.reroute, max_rounds=3)

    text = str(ended.value).splitlines()
    assert text[0] == "the group g cannot be closed on the grid"
    assert text[1] == (
        "  Room claims (--path-length-claim-rounds 3): 1 round(s) ripped up nets and routed "
        "them again to make room."
    )
    assert text[2].endswith("; the matching after it ended by the error above")
    assert text[3] == (
        "  The error is of the matching on the routes after round 1, not of the first routing."
    )


def test_a_stage_reported_again_after_a_reroute_replaces_what_it_found_before(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """Two rounds: the notes of the records are counted once, those of the last report."""
    monkeypatch.setattr(
        stages,
        "stage_findings",
        lambda stage, _settings, product: [
            Finding(f"{stage}.note", NOTE, str(net), "a note") for net in product
        ],
    )
    kept = stages.StageFindings()

    def observer(stage: str, settings: object, product: object) -> None:
        kept.take(stage, settings, product)

    with stage_observer.observe_stages(observer):
        stage_observer.notify("routed", None, ["a", "b"])
        stage_observer.notify("records", None, ["a", "b"])
        stage_observer.notify("verified", None, ["a"])
        for nets in (["a", "b", "c"], ["b"]):  # two rounds of a claim
            stage_observer.notify("records", None, nets, replaces=True)
            stage_observer.notify("verified", None, [], replaces=True)
        assert not stage_observer.replaces_earlier_report()
        # a second run of a stage that replaces nothing is counted beside the first
        stage_observer.notify("routed", None, ["z"])

    assert [(finding.check, finding.subject) for finding in kept.findings] == [
        ("routed.note", "a"),
        ("routed.note", "b"),
        ("records.note", "b"),
        ("routed.note", "z"),
    ]


def _open_session(*, crossings: bool = False) -> RouteNetsRustSession:
    session = object.__new__(RouteNetsRustSession)
    session.settings = SimpleNamespace(enable_crossings=crossings)  # type: ignore[assignment]
    session._state = SimpleNamespace()  # type: ignore[assignment]
    session._route_jobs = []
    session._routed = SimpleNamespace(astar_elapsed_s=0.0, detour_pass_reroutes=None)  # type: ignore[assignment]
    return session


def test_the_session_closes_itself_on_a_batch_that_does_not_route(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    failed = RerouteOutcome("failed", (), 3, "no route")
    monkeypatch.setattr(session_module, "rip_up_and_reroute", lambda *_args: failed)
    session = _open_session()

    assert session.reroute([3, 4]) == (failed, None)

    with pytest.raises(RuntimeError, match="the routing session is not open"):
        session.reroute([3])


def test_the_session_routes_no_net_again_with_crossings_on_or_before_its_records() -> None:
    with pytest.raises(RuntimeError, match="routes no net again: the routing runs with crossings"):
        _open_session(crossings=True).reroute([1])
    unfinished = _open_session()
    unfinished._routed = None
    with pytest.raises(RuntimeError, match="has no records yet"):
        unfinished.reroute([1])


def test_the_count_of_unmet_nets_leaves_out_the_declared_groups() -> None:
    acceptance = {
        "failed_groups": [
            {"node_name": "g", "failures": [{}, {}]},
            {"node_name": "declared", "failures": [{}]},
            {"node_name": "h", "failures": [{}]},
        ],
        "realized_failed_groups": [{"node_name": "r"}],
    }

    assert unmet_edge_count(acceptance, frozenset({"g", "h", "r"})) == 3  # type: ignore[arg-type]
    assert unmet_edge_count(acceptance, frozenset()) == 0  # type: ignore[arg-type]


def _claim_records(claim: RoomClaim, length_um: float) -> list[SimpleNamespace]:
    return [
        SimpleNamespace(
            net_name=edge.net_name,
            source=edge.source,
            target=edge.target,
            net_id=index,
            total_length_um=length_um,
            corrected_centerline_um=((0.0, 0.0), (length_um, 0.0)),
        )
        for index, edge in enumerate(claim.edges)
    ]


def _matching_on_stand_ins(session: SimpleNamespace) -> MatchingFailedError:
    """`_match_with_room_claims` on matchings that always leave one net unmet."""
    run = _Run([1, 1])
    artifacts = SimpleNamespace(routed_net_records=_claim_records(_claim(), 100.0))
    options = SimpleNamespace(realization=SimpleNamespace(enable_checked_endpoint_correction=False))
    with pytest.raises(MatchingFailedError) as ended:
        routing_api._match_with_room_claims(
            session,  # type: ignore[arg-type]
            lambda _artifacts, _timings_s: run.match(),  # type: ignore[arg-type,return-value]
            artifacts,  # type: ignore[arg-type]
            options,  # type: ignore[arg-type]
            max_rounds=3,
            pipeline_timings_s={},
        )
    return ended.value


def test_the_flow_hands_the_refusal_of_the_session_to_the_loop() -> None:
    asked: list[object] = []
    session = SimpleNamespace(
        why_no_reroute=lambda: "the routing runs with crossings on", reroute=asked.append
    )

    failure = _matching_on_stand_ins(session)

    assert asked == [] and failure.claim_rounds is not None
    assert failure.claim_rounds.stop == claim_rounds.REFUSED
    assert "room_claims" not in failure.analysis_info  # no round was made


def test_the_flow_puts_the_rounds_on_the_analysis_of_a_failure() -> None:
    rerouted = SimpleNamespace(
        routed_net_records=_claim_records(_claim(), 90.0), route_nets_timings_s={}
    )
    session = SimpleNamespace(
        why_no_reroute=lambda: None,
        reroute=lambda _net_ids: (RerouteOutcome("routed", (0, 1), None, None), rerouted),
    )
    fallbacks.reset()

    failure = _matching_on_stand_ins(session)

    booked = failure.analysis_info["room_claims"]
    assert booked["stop"] == claim_rounds.NOT_LOWERED and not booked["matched"]
    (made,) = booked["rounds"]
    assert (made["unmet_before"], made["unmet_after"]) == (1, 1)
    assert [net["after_um"] for net in made["nets"]] == [90.0, 90.0]
    fallbacks.reset()
