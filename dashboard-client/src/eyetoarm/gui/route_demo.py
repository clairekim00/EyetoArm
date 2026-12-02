"""BC-01 창고 격자와 모의 경로. 목표 ID는 예제에서 직접 지정한다."""

from dataclasses import dataclass

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QHBoxLayout, QVBoxLayout, QWidget

from eyetoarm.gui import theme
from eyetoarm.gui.widgets import label, pill

Point = tuple[float, float]


@dataclass(frozen=True)
class DemoPath:
    goal_id: str
    stamp: int
    points: tuple[Point, ...]


@dataclass
class DemoRouteState:
    goal_id: str = ""
    path: DemoPath | None = None

    def start_goal(self, goal_id: str) -> None:
        self.goal_id = goal_id
        self.path = None

    def accept_path(self, path: DemoPath) -> bool:
        if path.goal_id != self.goal_id or (self.path and path.stamp <= self.path.stamp):
            return False
        self.path = path
        return True

    def finish_goal(self, goal_id: str) -> bool:
        if goal_id != self.goal_id:
            return False
        self.goal_id = ""
        self.path = None
        return True


FIRST = DemoPath("A", 10, ((1, 2), (3, 2), (3, 7), (8, 7)))
REPLAN = DemoPath("A", 20, ((2, 2), (5, 2), (5, 7), (8, 7)))
NEXT_GOAL = DemoPath("B", 30, ((4, 2), (6, 2), (6, 4), (9, 4)))


class RouteGrid(QWidget):
    def __init__(self, state: DemoRouteState) -> None:
        super().__init__()
        self.state = state
        self.setMinimumHeight(230)
        self.setAccessibleName("창고 모의 경로 격자")

    def paintEvent(self, event) -> None:  # noqa: N802
        with QPainter(self) as painter:
            painter.setRenderHint(QPainter.RenderHint.Antialiasing)
            area = QRectF(self.rect()).adjusted(12, 12, -12, -12)
            painter.fillRect(area, QColor(theme.BG))
            painter.setPen(QPen(QColor(theme.LINE), 1))

            def point(x: float, y: float) -> QPointF:
                return QPointF(area.left() + x * area.width() / 10, area.bottom() - y * area.height() / 10)

            for index in range(11):
                painter.drawLine(point(index, 0), point(index, 10))
                painter.drawLine(point(0, index), point(10, index))
            if self.state.path is None:
                painter.setPen(QColor(theme.DIM))
                painter.drawText(area, Qt.AlignmentFlag.AlignCenter, "표시할 계획 경로 없음")
                return

            vertices = QPolygonF([point(x, y) for x, y in self.state.path.points])
            painter.setPen(QPen(QColor(theme.ACCENT), 3))
            painter.drawPolyline(vertices)
            painter.setBrush(QColor(theme.ACCENT))
            painter.drawEllipse(vertices[0], 5, 5)
            painter.setBrush(QColor(theme.BG))
            painter.drawEllipse(vertices[-1], 6, 6)


class RouteDemo(QWidget):
    """버튼을 누를 때마다 한 사건을 재생해 지도 갱신 결과를 보여준다."""

    def __init__(self) -> None:
        super().__init__()
        self.state = DemoRouteState()
        self.grid = RouteGrid(self.state)
        self.status = label("", "Caption", wrap=True)
        self.advance = pill("다음 사건", "small")
        reset = pill("처음부터", "small")
        actions = QHBoxLayout()
        actions.addWidget(self.advance)
        actions.addWidget(reset)
        actions.addStretch(1)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addLayout(actions)
        layout.addWidget(self.status)
        layout.addWidget(self.grid, 1)
        self.steps = (
            self._first_path, self._replan, self._late_path,
            self._new_goal, self._old_goal_ended, self._finish,
        )
        self.advance.clicked.connect(self._advance)
        reset.clicked.connect(self._reset)
        self._reset()

    def _reset(self) -> None:
        self.state.start_goal("")
        self.step = 0
        self.status.setText("다음 사건을 눌러 모의 주행을 시작하세요.")
        self.advance.setEnabled(True)
        self.grid.update()

    def _advance(self) -> None:
        message = self.steps[self.step]()
        self.step += 1
        self.advance.setEnabled(self.step < len(self.steps))
        path = self.state.path
        current = f"표시 중 · 목표 {path.goal_id} · 예제 stamp {path.stamp}" if path else "표시 중인 경로 없음"
        self.status.setText(f"{message}  |  {current}")
        self.grid.update()

    def _first_path(self) -> str:
        self.state.start_goal("A")
        self.state.accept_path(FIRST)
        return "목표 A의 첫 계획 수신"

    def _replan(self) -> str:
        self.state.accept_path(REPLAN)
        return "목표 A의 새 계획 수신"

    def _late_path(self) -> str:
        self.state.accept_path(FIRST)
        return "목표 A의 이전 계획이 늦게 도착"

    def _new_goal(self) -> str:
        self.state.start_goal("B")
        self.state.accept_path(NEXT_GOAL)
        return "목표 B의 계획 수신"

    def _old_goal_ended(self) -> str:
        self.state.finish_goal("A")
        return "이전 목표 A 취소(CANCELED)"

    def _finish(self) -> str:
        self.state.finish_goal("B")
        return "현재 목표 B 도착(SUCCEEDED)"
