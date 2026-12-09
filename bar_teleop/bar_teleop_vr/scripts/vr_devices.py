"""Operator-facing headset profiles and their ADB identities."""

import re


MODEL_LABELS = {
    'pico4u': 'PICO 4 Ultra',
    'pico5': 'PICO 5 Space Pro Enterprise',
    'quest3': 'Meta Quest 3',
    'quest3s': 'Meta Quest 3S',
}


def device_family(key):
    if key in ('pico', 'pico4u', 'pico5'):
        return 'pico'
    if key in ('quest', 'quest3', 'quest3s'):
        return 'quest'
    return ''


def identify_kind(manufacturer, model):
    value = f'{manufacturer} {model}'.lower()
    if 'pico' in value:
        return 'pico'
    if any(name in value for name in ('quest', 'oculus', 'meta')):
        return 'quest'
    return ''


def identify_model(family, model, product=''):
    name = re.sub(r'[\s_-]', '', model.casefold())
    if family == 'pico':
        if name in ('a9210', 'a92y0') or name.startswith('pico4ultra'):
            return 'pico4u'
        if name == 'b3110' or 'spaceproenterprise' in name or product.lower() == 'swan':
            return 'pico5'
    if family == 'quest':
        # Android phones may also report "panther". Check the vendor/family first.
        if name in ('quest3s', 'metaquest3s', 'oculusquest3s', 'panther'):
            return 'quest3s'
        if name in ('quest3', 'metaquest3', 'oculusquest3', 'eureka'):
            return 'quest3'
        return {'panther': 'quest3s', 'eureka': 'quest3'}.get(product.lower(), '')
    return ''
