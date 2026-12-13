function xdotbar_o = ReferenceGenerator( wTt,  tTo, wTog)

    feedbackGain = 1;
    wTo = wTt*tTo;
    [angErr, linErr] = CartesianError(wTog, wTo);
    xdotbar_o = [Saturate(feedbackGain*angErr, 0.3); Saturate(feedbackGain*linErr, 0.3)];

end

