function lightTheme(fig)
%LIGHTTHEME  Force the light graphics theme (R2025a+ may default to dark).
try
    theme(fig, 'light');
catch
    % older releases have no themes - figures are light already
end
end
