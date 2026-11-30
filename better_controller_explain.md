Upon examining the frequency response of the designed controller we see that main limiting factor of controller parameters is peak voltage. 

We can calculate how peak voltage is affected by natrual frequency and damping ratio by re-organizing our control equations. Knowing from the block diagram of the control system that Y_actual(s) = V(S)P(s)K(s) where V is the voltage, P is the motor plant, and K is the blocks to convert motor angle to Y, then V = PK/Y, then for Y plug in the laplace domain model of the entire control system.

Since an a step in a signal is an infinit sum of sinuisodal waves, according to fourier coeffecients, if we can midigate the higher frequency componenets of the step, we can reduce the total sum of the waves and hence the peak voltage. The easist wave to remove this higher frequencies from our step input is to pass the input through a lowpass filter. 

In part C we zeta was selected to be 0.99, since a damping ratio of one corresponds to critical damping, and our chosen value is already pretty close so we can fix zeta at one to free up another configuration variable for plotting, tau corresponding to the cutoff frequency of a first order low pass filter in the form of 1 / (1 + tau*s). 

Looking at how max voltage varies with omega and tau we find the following plot:

(image here)

we can see that we can support much higher omegas using some low pass filtering. We choose a value at the corner on the plot where we see bigger gains in omega without sacrificing tau.

Now, simulating in we see that system preforms signifigatly better with a 3.77 second settling time and and over shoot of 5.15% overshoot!