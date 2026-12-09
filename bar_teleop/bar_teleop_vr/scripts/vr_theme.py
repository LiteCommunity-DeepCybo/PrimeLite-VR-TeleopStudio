"""Native Tk styles for the Prime Lite operator console."""

import subprocess
from tkinter import font, ttk


BACKGROUND = '#f3f6fa'
SURFACE = '#ffffff'
INK = '#102c47'
MUTED = '#53687b'
ACCENT = '#0866b9'
BORDER = '#d8e1ea'
RAIL = '#11283f'
DIGEST = '#fbfdff'
HERO = '#e8f1f8'

# Reference-station status colours for result text and scan badges. They reuse
# the same green/brown/red family as the readiness styles below.
GOOD_TEXT = '#16614a'
WARN_TEXT = '#7b4f0c'
FAULT_TEXT = '#953c30'
SCAN_GOOD = '#14614f'
SCAN_ATTENTION = '#914627'


def configure_display_scale(root):
    """Apply the desktop font DPI before Tk creates any widgets or style fonts."""
    dpi = root.winfo_fpixels('1i')
    if root.tk.call('tk', 'windowingsystem') == 'x11':
        # Xorg can report 96 DPI even when GNOME is drawing the desktop at 200%.
        try:
            resource = subprocess.check_output(
                ['xrdb', '-get', 'Xft.dpi'], stderr=subprocess.DEVNULL, timeout=1)
            desktop_dpi = float(resource)
        except (OSError, subprocess.SubprocessError, ValueError):
            pass
        else:
            if 48 <= desktop_dpi <= 768:
                root.tk.call('tk', 'scaling', desktop_dpi / 72)
                dpi = desktop_dpi
    return dpi / 96


def configure_theme(root, density='normal'):
    """Size existing controls in points for the available workspace and desktop DPI."""
    # Xft resolves point fonts using its own DPI even when the small-screen layout
    # has a lower effective DPI. Use the same Tk scale for text and padding.
    pixels_per_point = root.winfo_fpixels('1p')

    def font_size(points):
        return -max(1, round(points * pixels_per_point))

    level = ('normal', 'compact', 'dense').index(density)
    body = (12, 11, 11)[level]
    small = body - 1
    heading = (15, 14, 13)[level]
    brand_title = (22, 19, 17)[level]
    page_title = (24, 21, 18)[level]
    side_pad = ('8p', '6p', '4p')[level]
    button_pad = ('4p', '3p', '1p')[level]
    families = set(font.families(root))
    family = next((name for name in ('Noto Sans CJK SC', 'Microsoft YaHei',
                                     'WenQuanYi Micro Hei', 'WenQuanYi Zen Hei')
                   if name in families), font.nametofont('TkDefaultFont', root=root).actual('family'))
    mono = next((name for name in ('DejaVu Sans Mono', 'Noto Sans Mono CJK SC')
                 if name in families), font.nametofont('TkFixedFont', root=root).actual('family'))
    for name in ('TkDefaultFont', 'TkTextFont', 'TkMenuFont'):
        font.nametofont(name, root=root).configure(family=family, size=font_size(body))
    font.nametofont('TkFixedFont', root=root).configure(family=mono, size=font_size(body))
    root.option_add('*TCombobox*Listbox.font', 'TkTextFont')

    root.configure(background=BACKGROUND)
    style = ttk.Style(root)
    if style.theme_use() != 'clam':
        style.theme_use('clam')
    style.configure('.', font=(family, font_size(body)), foreground=INK)
    style.configure('TFrame', background=SURFACE)
    style.configure('TLabel', background=SURFACE, foreground=INK)
    style.configure('Shell.TFrame', background=BACKGROUND)
    style.configure('Surface.TFrame', background=SURFACE)
    style.configure('Divider.TFrame', background=BORDER)

    style.configure('Header.TFrame', background=SURFACE)
    style.configure('Version.TFrame', background='#ccdfed')
    style.configure('Header.TLabel', background=SURFACE)
    style.configure('Title.TLabel', background=SURFACE, foreground='#182e46',
                    font=(family, font_size(brand_title), 'bold'))
    style.configure('Product.TLabel', background=SURFACE, foreground='#263f55',
                    font=(family, font_size(brand_title - 4), 'bold'))
    style.configure('Subtitle.TLabel', background=SURFACE, foreground='#526975',
                    font=(family, font_size(small)))
    style.configure('Version.TLabel', background='#edf6fc', foreground='#215480',
                    font=(mono, font_size(small)), padding=(7, 2))

    style.configure('Rail.TFrame', background=RAIL)
    style.configure('Nav.TButton', background=RAIL, foreground='#c9d8e4', borderwidth=0,
                    relief='flat', anchor='w', padding=(side_pad, button_pad), font=(family, font_size(body), 'bold'))
    style.map('Nav.TButton', background=[('disabled', RAIL), ('active', '#263f55')],
              foreground=[('disabled', '#9eb0bf'), ('active', SURFACE), ('!disabled', '#c9d8e4')])
    style.configure('Selected.Nav.TButton', background='#0864b8', foreground=SURFACE)
    style.map('Selected.Nav.TButton', background=[('disabled', RAIL), ('pressed', '#054b8a'),
                                                  ('!disabled', '#0864b8')],
              foreground=[('disabled', '#9eb0bf'), ('!disabled', SURFACE)])

    style.configure('Digest.TFrame', background=DIGEST)
    style.configure('Digest.TLabel', background=DIGEST, foreground=INK, font=(family, font_size(small)))
    style.configure('DigestTitle.TLabel', background=DIGEST, foreground=INK,
                    font=(family, font_size(heading), 'bold'))
    style.configure('DigestMuted.TLabel', background=DIGEST, foreground=MUTED,
                    font=(family, font_size(small)))
    style.configure('Hero.TFrame', background=HERO)
    style.configure('HeroTitle.TLabel', background=HERO, foreground=INK,
                    font=(family, font_size(page_title + 2), 'bold'))
    style.configure('HeroText.TLabel', background=HERO, foreground='#354e65', font=(family, font_size(body)))
    style.configure('PageTitle.TLabel', background=BACKGROUND, foreground=INK,
                    font=(family, font_size(page_title), 'bold'))

    style.configure('Muted.TLabel', foreground=MUTED, font=(family, font_size(small)))
    style.configure('Section.TLabel', font=(family, font_size(heading), 'bold'))
    # Calibration stage line, progress bar and outcome lines.
    style.configure('Stage.TLabel', background=SURFACE, foreground=INK,
                    font=(family, font_size(body), 'bold'))
    style.configure('OutcomeGood.TLabel', background=SURFACE, foreground=GOOD_TEXT)
    style.configure('OutcomeWarn.TLabel', background=SURFACE, foreground=WARN_TEXT)
    style.configure('OutcomeFault.TLabel', background=SURFACE, foreground=FAULT_TEXT)
    style.configure('Calibration.Horizontal.TProgressbar', background=ACCENT, troughcolor='#e3eaf2',
                    bordercolor=BORDER, lightcolor=ACCENT, darkcolor=ACCENT)
    style.configure('Footer.TLabel', background=BACKGROUND, foreground=MUTED, font=(family, font_size(small)))
    style.configure('Status.TLabel', background=DIGEST, font=(family, font_size(body)), foreground=INK)
    style.configure('Ready.Status.TLabel', foreground='#16614a')
    style.configure('Limited.Status.TLabel', foreground='#7b4f0c')
    style.configure('Fault.Status.TLabel', foreground='#953c30')
    style.configure('SimBadge.TLabel', background='#e4f5ec', foreground='#16614a',
                    font=(family, font_size(small), 'bold'), padding=(9, 4))
    style.configure('HardwareBadge.TLabel', background='#fff0d5', foreground='#7b4f0c',
                    font=(family, font_size(small), 'bold'), padding=(9, 4))
    style.configure('TLabelframe', background=SURFACE, bordercolor=BORDER,
                    borderwidth=1, relief='solid')
    style.configure('TLabelframe.Label', background=SURFACE, foreground=INK,
                    font=(family, font_size(body + 1), 'bold'))
    # The field element draws a single stroke even on cards with flat label widgets.
    style.layout('WorkflowCard.TLabelframe', [('WorkflowCard.field', {'sticky': 'nswe'})])
    style.configure('WorkflowCard.TLabelframe', background=SURFACE, fieldbackground=SURFACE,
                    bordercolor=BORDER, lightcolor=SURFACE, darkcolor=SURFACE)
    style.configure('StepNumber.TLabel', background='#edf5ff', foreground='#15598e',
                    font=(mono, font_size(small), 'bold'), padding=(6, 3), anchor='center')
    style.configure('CardTitle.TLabel', background=SURFACE, foreground=INK,
                    font=(family, font_size(heading), 'bold'))

    style.configure('TButton', background=SURFACE, foreground=INK, bordercolor='#b9cad9',
                    lightcolor=SURFACE, darkcolor=SURFACE, padding=(side_pad, button_pad), relief='raised', borderwidth=1,
                    font=(family, font_size(body), 'bold'), width=0)
    # Run-mode selector buttons sit alone below the hero, so they read as the
    # primary choice on the device page instead of a card-head toggle. Keep the
    # height near 40-50 logical px at every density (see test_vr_gui_layout).
    mode_pad_x, mode_pad_y = (('22p', '4p'), ('16p', '4p'), ('12p', '4p'))[level]
    mode_font = body + 4
    style.configure('Mode.TFrame', background=SURFACE)
    style.configure('ModeTitle.TLabel', background=SURFACE, foreground=INK,
                    font=(family, font_size(body + 2), 'bold'))
    style.configure('Mode.TButton', background=SURFACE, foreground=INK,
                    bordercolor='#9fb7ca', lightcolor=SURFACE, darkcolor=SURFACE,
                    padding=(mode_pad_x, mode_pad_y), relief='raised', borderwidth=1,
                    font=(family, font_size(mode_font), 'bold'), width=0)
    style.map('Mode.TButton',
              background=[('disabled', '#f1f4f6'), ('pressed', '#dce9f1'),
                          ('active', '#eaf1f5')],
              foreground=[('disabled', '#667788')],
              bordercolor=[('focus', '#cc8129'), ('active', '#829ba8')])
    style.configure('Mode.Selected.TButton', background=ACCENT, foreground=SURFACE,
                    bordercolor=ACCENT, lightcolor=ACCENT, darkcolor=ACCENT,
                    padding=(mode_pad_x, mode_pad_y), relief='raised', borderwidth=1,
                    font=(family, font_size(mode_font), 'bold'), width=0)
    style.map('Mode.Selected.TButton',
              background=[('disabled', '#e6edf4'), ('active', '#054b8a'),
                          ('pressed', '#054b8a')],
              foreground=[('disabled', '#526a7d'), ('!disabled', SURFACE)],
              bordercolor=[('disabled', BORDER), ('focus', '#cc8129'),
                           ('active', '#054b8a')])
    style.map('TButton', background=[('disabled', '#f1f4f6'), ('pressed', '#dce9f1'),
                                    ('active', '#eaf1f5')],
              foreground=[('disabled', '#667788')],
              bordercolor=[('focus', '#cc8129'), ('active', '#829ba8')])
    style.configure('Primary.TButton', background=ACCENT, foreground=SURFACE, bordercolor=ACCENT,
                    lightcolor=ACCENT, darkcolor=ACCENT)
    style.map('Primary.TButton', background=[('disabled', '#e6edf4'), ('active', '#054b8a')],
              foreground=[('disabled', '#526a7d'), ('!disabled', SURFACE)],
              bordercolor=[('disabled', BORDER), ('focus', '#cc8129'), ('active', '#054b8a')])
    style.configure('Danger.TButton', background='#fff3ef', foreground='#953c30',
                    bordercolor='#e7c5bf')
    style.map('Danger.TButton', background=[('disabled', '#f1f4f6'), ('active', '#ffe4dc')],
              foreground=[('disabled', '#667788')])
    for kind in ('TEntry', 'TCombobox'):
        style.configure(kind, padding=(side_pad, button_pad), fieldbackground=SURFACE, bordercolor='#b9cad9',
                        lightcolor=SURFACE, darkcolor=SURFACE, selectbackground=ACCENT)
        style.map(kind, bordercolor=[('focus', ACCENT)],
                  fieldbackground=[('disabled', '#f1f4f6'), ('readonly', SURFACE)],
                  foreground=[('disabled', '#667788')])
    style.configure('TCheckbutton', background=SURFACE, padding=(0, button_pad),
                    indicatorsize=root.winfo_pixels(f'{body}p'))
    style.map('TCheckbutton', background=[('active', SURFACE)])
    style.configure('TCombobox', arrowsize=root.winfo_pixels(f'{body}p'))
    style.configure('TNotebook', background=BACKGROUND, borderwidth=0, tabmargins=(0, 0, 0, 0))
    style.configure('TNotebook.Tab', background=BACKGROUND, foreground=MUTED, padding=(16, 9))
    style.map('TNotebook.Tab', background=[('selected', SURFACE)], foreground=[('selected', ACCENT)])
    # Clam's Notebook.client paints a two-pixel bevel regardless of borderwidth.
    style.layout('Studio.TNotebook', [('Notebook.background', {'sticky': 'nswe'})])
    style.layout('Studio.TNotebook.Tab', [])
    style.configure('Studio.TNotebook', tabmargins=0, borderwidth=0)
    style.configure('TPanedwindow', background=BACKGROUND, sashwidth=8)
    style.configure('Vertical.TScrollbar', background='#c3d1de', troughcolor=SURFACE,
                    bordercolor=SURFACE, arrowcolor=MUTED, arrowsize=root.winfo_pixels(f'{body}p'), relief='flat')

    style.configure('WorkflowTitle.TLabel', background=BACKGROUND, foreground=INK, font=(family, font_size(heading + 1), 'bold'))
    style.configure('Text.TButton', background=BACKGROUND, foreground=MUTED, relief='flat', borderwidth=0,
                    font=(family, font_size(small)), padding=(side_pad, '1p'))
    style.map('Text.TButton', background=[('active', '#e7eff6')])
    style.configure('Console.TFrame', background=DIGEST)
    style.configure('Console.TLabel', background=DIGEST, foreground=INK,
                    font=(family, font_size(body + 1), 'bold'))
    style.configure('Console.TButton', background=DIGEST, foreground=ACCENT, relief='flat',
                    font=(family, font_size(small), 'bold'), padding=(side_pad, '1p'), borderwidth=0)
    style.map('Console.TButton', background=[('active', '#e9f1f6')])
    return family
