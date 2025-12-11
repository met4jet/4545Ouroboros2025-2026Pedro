import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.ftc.NextFTCOpMode;

public class MyOpMode extends NextFTCOpMode
{
    {
        addComponents(
                new MyComponent(),
                BindingsComponent.INSTANCE);
    }

    @Override public void onInit() { }
    @Override public void onWaitForStart() { }
    @Override public void onStartButtonPressed() { }
    @Override public void onUpdate() { }
    @Override public void onStop() { }
}