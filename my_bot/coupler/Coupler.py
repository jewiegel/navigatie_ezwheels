"""Koppelstappen van de kar-klink, zonder ROS (tijd komt van buiten: testbaar).

Hardware (via micro-ROS, zie CouplerNode.py):
  - inductieve sensor LJ12A3-4-Z/BX: True = de koppelbout van de kar zit boven de koppelplaat
  - servo TD-8120MG: zet de klink open of dicht. GEEN positiefeedback: of de klink dicht is,
    volgt alleen uit de tijd sinds het commando (worst case 0,18 s per 60 graden, met marge).

Stappen:
  vergrendelen:  bout stabiel gezien -> servo dicht -> reistijd wachten -> bout nog steeds
                 gezien in een sensorbericht van na de reistijd -> VERGRENDELD. Bout weg tijdens het sluiten: klink weer open, mislukt.
  ontgrendelen:  servo open -> reistijd wachten -> OPEN. (De bout blijft gezien tot de robot
                 onder de kar uit rijdt; dat controleert de undock-actie.)
  vergrendeld:   bout langer dan bolt_lost_s weg = de kar is los geraakt -> FOUT (CouplerNode
                 meldt de kar dan los: cart/set_attached false).
  hardware:      geen sensorbericht in hw_timeout_s = microcontroller weg: niet koppelen of
                 ontkoppelen; was hij bezig, dan FOUT.

Bij het opstarten is de stand ONBEKEND en wordt de servo niet aangestuurd: na een herstart
met de kar vast mag de klink niet vanzelf opengaan.
"""
from dataclasses import dataclass
from enum import Enum


# Begin van de weigering als de bout niet stabiel in beeld is: opnieuw vragen kan helpen (dock_cart)
BOLT_NOT_READY = ('koppelbout niet gedetecteerd', 'koppelbout nog geen')


class CouplerState(Enum):
    ONBEKEND = 'onbekend'
    OPEN = 'open'
    SLUITEN = 'sluiten'
    VERGRENDELD = 'vergrendeld'
    OPENEN = 'openen'
    FOUT = 'fout'


@dataclass
class CouplerConfig:
    open_deg: float = 0.0          # servostand klink open
    closed_deg: float = 90.0       # servostand klink dicht
    s_per_60deg: float = 0.18      # worst case uit de datasheet (0,14-0,18 s/60 graden)
    travel_margin: float = 1.5     # reistijd x dit (belasting, spanning)
    bolt_stable_s: float = 0.2     # bout zo lang onafgebroken gezien voor het sluiten
    hw_timeout_s: float = 0.5      # zo lang geen sensorbericht = hardware weg
    bolt_lost_s: float = 5.0       # vergrendeld en de bout zo lang weg = kar los (hobbels: kort weg)

    def travel_s(self, from_deg, to_deg):
        return abs(to_deg - from_deg) / 60.0 * self.s_per_60deg * self.travel_margin


class Coupler:

    def __init__(self, config: CouplerConfig):
        self.cfg = config
        self.state = CouplerState.ONBEKEND
        self.reason = 'opgestart: stand van de klink onbekend'
        self.servo_deg = None          # laatste commando; None = nog niets gestuurd
        self._bolt = False
        self._bolt_since = None        # sinds wanneer onafgebroken gezien (None = niet gezien)
        self._bolt_lost_since = None   # sinds wanneer weg
        self._last_msg = None
        self._deadline = None
        self._result = None            # (success, message) van de laatste opdracht
        self._recovering = False       # klink gaat weer open na een mislukt sluiten

    # ── Invoer ────────────────────────────────────────────────────────────────

    def on_bolt(self, detected: bool, now: float):
        self._last_msg = now
        if detected and not self._bolt:
            self._bolt_since, self._bolt_lost_since = now, None
        elif not detected and self._bolt:
            self._bolt_since, self._bolt_lost_since = None, now
        self._bolt = detected

    @property
    def bolt(self):
        return self._bolt

    def online(self, now):
        return self._last_msg is not None and now - self._last_msg <= self.cfg.hw_timeout_s

    def bolt_stable(self, now):
        return self._bolt_since is not None and now - self._bolt_since >= self.cfg.bolt_stable_s

    # ── Opdrachten ────────────────────────────────────────────────────────────

    def request_lock(self, now):
        """Start het vergrendelen. Geeft (gestart, bericht); gestart=False: geweigerd, of al
        vergrendeld (dan is bericht 'al vergrendeld' en is er niets te wachten)."""
        refused = self._refuse(now)
        if refused:
            return False, refused
        if self.state is CouplerState.VERGRENDELD:
            return False, 'al vergrendeld'
        if not self.bolt_stable(now):
            return False, ('koppelbout niet gedetecteerd: de robot staat niet goed onder de kar'
                           if not self._bolt else
                           f'koppelbout nog geen {self.cfg.bolt_stable_s:.1f} s stabiel gezien')
        self._move(CouplerState.SLUITEN, self.cfg.closed_deg, now)
        return True, 'klink sluiten'

    def request_unlock(self, now):
        """Start het ontgrendelen; zie request_lock."""
        refused = self._refuse(now)
        if refused:
            return False, refused
        if self.state is CouplerState.OPEN:
            return False, 'al open'
        self._move(CouplerState.OPENEN, self.cfg.open_deg, now)
        return True, 'klink openen'

    def take_result(self):
        """(success, bericht) zodra de lopende opdracht klaar is, anders None."""
        result, self._result = self._result, None
        return result

    @property
    def busy(self):
        return self.state in (CouplerState.SLUITEN, CouplerState.OPENEN)

    # ── Tijd ──────────────────────────────────────────────────────────────────

    def update(self, now):
        """Periodiek aanroepen (bv. 20 Hz). Geeft een bericht als de stand veranderde."""
        if self.busy and not self.online(now):
            return self._finish(CouplerState.FOUT, False,
                                'microcontroller reageert niet tijdens het bewegen van de klink')
        if self.state is CouplerState.SLUITEN:
            if not self._bolt:
                # Bout weg tijdens het sluiten: niet half dicht laten staan.
                self._move(CouplerState.OPENEN, self.cfg.open_deg, now)
                self._recovering = True
                self._result = (False, 'koppelbout weg tijdens het sluiten: klink weer open')
                self.reason = self._result[1]
                return self.reason
            if self._fresh_after_travel():
                return self._finish(CouplerState.VERGRENDELD, True, 'kar vergrendeld')
        elif self.state is CouplerState.OPENEN and self._fresh_after_travel():
            if self._recovering:   # openen na een mislukt sluiten: dat is al gemeld
                self.state, self._deadline, self._recovering = CouplerState.OPEN, None, False
                return 'klink open'
            return self._finish(CouplerState.OPEN, True, 'klink open')
        elif (self.state is CouplerState.VERGRENDELD and self._bolt_lost_since is not None
              and now - self._bolt_lost_since >= self.cfg.bolt_lost_s):
            self.state = CouplerState.FOUT
            self.reason = 'koppelbout weg terwijl de klink dicht is: kar los geraakt?'
            return self.reason
        return None

    # ── Intern ────────────────────────────────────────────────────────────────

    def _fresh_after_travel(self):
        """Reistijd voorbij én daarna nog een sensorbericht: de microcontroller leefde na de
        beweging, en (sluiten) de bout zat er toen nog. Komt er geen bericht meer, dan wordt
        het FOUT via hw_timeout_s."""
        return self._last_msg is not None and self._last_msg >= self._deadline

    def _refuse(self, now):
        if not self.online(now):
            return 'microcontroller niet bereikbaar (geen sensorberichten)'
        if self.busy:
            return f'klink is nog bezig ({self.state.value})'
        return None

    def _move(self, state, target, now):
        start = self.servo_deg
        if start is None:   # onbekende stand: de hele slag rekenen
            start = self.cfg.closed_deg if target == self.cfg.open_deg else self.cfg.open_deg
        self.state, self.servo_deg = state, target
        self._deadline = now + self.cfg.travel_s(start, target)
        self._result = None
        self._recovering = False
        self.reason = ''

    def _finish(self, state, success, message):
        self.state, self._deadline = state, None
        self._result = (success, message)
        self.reason = '' if success else message
        return message
