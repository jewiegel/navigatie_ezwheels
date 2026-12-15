#!/usr/bin/env python3
"""Voorwaarden voor modi. Nieuwe: klasse op Precondition met een eigen name, en toevoegen aan
de lijst in ModeManagerNode."""
from mode_manager.application.Ports import CartMonitor, Precondition
from mode_manager.domain import Result


class CartCoupled(Precondition):
    name = 'cart_coupled'

    def __init__(self, cart: CartMonitor):
        self._cart = cart

    def check(self) -> Result:
        return Result.ok() if self._cart.is_coupled() else Result.fail(
            'kar niet gekoppeld (eerst dock_cart, of cart/set_attached true)')
