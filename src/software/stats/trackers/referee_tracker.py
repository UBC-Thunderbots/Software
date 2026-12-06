import queue
from typing import Callable, override

import proto.import_all_protos as protos
from software.stats.logs.event_log import EventType
from software.stats.trackers.tracker import Tracker
from software.thunderscope.proto_unix_io import ProtoUnixIO
from software.thunderscope.thread_safe_buffer import ThreadSafeBuffer


class RefereeTracker(Tracker):
    """Tracks Referee events, like goals and yellow / red cards for the friendly team only"""

    # we want to ignore all breaks, times before the game actually starts
    # and all penalty related stages
    STAGES_TO_IGNORE = [
        protos.Referee.Stage.PENALTY_SHOOTOUT_BREAK,
        protos.Referee.Stage.PENALTY_SHOOTOUT,
        protos.Referee.Stage.NORMAL_FIRST_HALF_PRE,
        protos.Referee.Stage.NORMAL_SECOND_HALF_PRE,
        protos.Referee.Stage.EXTRA_TIME_BREAK,
        protos.Referee.Stage.EXTRA_FIRST_HALF_PRE,
        protos.Referee.Stage.EXTRA_SECOND_HALF_PRE,
    ]

    def __init__(
        self,
        proto_unix_io: ProtoUnixIO,
        from_team: protos.Team,
        for_team: protos.Team,
        event_queue: queue.Queue,
        friendly_color_yellow: bool,
        toggle_logging: Callable[[bool], None] | None = None,
        **kwargs,
    ):
        """Initializes the RefereeTracker

        :param proto_unix_io: the proto unix io to get the game state from
        :param from_team: the team that this tracker is tracking from (events are from this team)
        :param for_team: the team that this tracker is tracking for (events are for this team)
                          default is same as the from_team, but can be different
        :param event_queue: the queue to write events to
        :param friendly_color_yellow: if the friendly color is yellow or blue
        """
        super().__init__(
            proto_unix_io=proto_unix_io,
            from_team=from_team,
            for_team=for_team,
            event_queue=event_queue,
            **kwargs,
        )

        self.referee_buffer = ThreadSafeBuffer(self.buffer_size, protos.Referee)
        self.proto_unix_io.register_observer(protos.Referee, self.referee_buffer)

        self.friendly_color_yellow = friendly_color_yellow

        # we can use this callback to turn on / off logging
        # during stages we don't care about
        self.toggle_logging = toggle_logging

        # On startup, the game controller sends the previous match's final state
        # until it resets the match. Nothing is logged until the first reset.
        self.match_started = False

        self.num_yellow_cards = 0
        self.num_red_cards = 0
        self.num_goals = 0

        self.curr_stage = None

    @override
    def refresh_tracker(self) -> None:
        """Refresh and log the latest referee information"""
        referee_msg = self.referee_buffer.get(block=False, return_cached=True)

        if not referee_msg:
            return

        game_stage = referee_msg.stage

        if not self.match_started:
            if game_stage != protos.Referee.Stage.NORMAL_FIRST_HALF_PRE:
                return
            self.match_started = True

        if game_stage in self.STAGES_TO_IGNORE:
            if self.toggle_logging:
                self.toggle_logging(False)
            return

        if self.toggle_logging:
            self.toggle_logging(True)

        # if game has just started, log a game start event once
        if game_stage == protos.Referee.Stage.NORMAL_FIRST_HALF:
            self.curr_stage = self._log_event_if_change(
                new_value=game_stage,
                old_value=self.curr_stage,
                event_type=EventType.GAME_START,
            )

        # if the game has just ended, log a game end event once
        if game_stage == protos.Referee.Stage.POST_GAME:
            self.curr_stage = self._log_event_if_change(
                new_value=game_stage,
                old_value=self.curr_stage,
                event_type=EventType.GAME_END,
            )
            return

        self.curr_stage = game_stage

        if referee_msg.HasField("yellow" if self.friendly_color_yellow else "blue"):
            team_info = (
                referee_msg.yellow if self.friendly_color_yellow else referee_msg.blue
            )

            if team_info.HasField("score"):
                self.num_goals = self._log_increases(
                    team_info.score, self.num_goals, EventType.GOAL_SCORED
                )

            if team_info.HasField("yellow_cards"):
                self.num_yellow_cards = self._log_increases(
                    team_info.yellow_cards, self.num_yellow_cards, EventType.YELLOW_CARD
                )

            if team_info.HasField("red_cards"):
                self.num_red_cards = self._log_increases(
                    team_info.red_cards, self.num_red_cards, EventType.RED_CARD
                )

    def _log_event_if_change(
        self, new_value: int, old_value: int, event_type: EventType
    ) -> int:
        """Logs an event of the given type if the given value has changed between old and new

        :param new_value: the new value
        :param old_value: the old value to compare with
        :param event_type: the type of event to log if a change is detected
        :return: the new value unchanged
        """
        if new_value != old_value:
            self.write_event(event_type=event_type)

        return new_value

    def _log_increases(
        self, new_value: int, old_value: int, event_type: EventType
    ) -> int:
        """Logs one event of the given type for each unit the value increased by.
        Decreases (e.g. totals reset to 0 for a new match) are not logged.

        :param new_value: the new total
        :param old_value: the previous total
        :param event_type: the type of event to log for each increase
        :return: the new total
        """
        for _ in range(new_value - old_value):
            self.write_event(event_type=event_type)

        return new_value
